//! Rigid groups in metres. Only the group matrices and the four-bar linkage
//! change each frame. Angles are absolute in the upper carriage's XY plane.
use crate::mesh::{Mesh, Vertex};
use glam::{vec2, vec3 as v, Mat4, Vec3};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

pub const BOOM: f32 = 5.65;
pub const STICK: f32 = 2.92;
pub const BUCKET: f32 = 1.48;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const BOTH: [f32; 2] = [-1., 1.];

#[derive(Debug, Clone, Copy)]
pub struct Pose {
    pub boom: f32,
    pub stick: f32,
    pub bucket: f32,
}
pub fn pivot() -> Vec3 {
    v(0.46, 1.48, 0.)
}
fn radial(angle: f32, r: f32) -> Vec3 {
    let (s, c) = angle.sin_cos();
    v(c * r, s * r, 0.)
}
fn elbow(p: Pose) -> Vec3 {
    pivot() + radial(p.boom, BOOM)
}
pub fn wrist(p: Pose) -> Vec3 {
    elbow(p) + radial(p.stick, STICK)
}
pub fn tip(p: Pose) -> Vec3 {
    wrist(p) + radial(p.bucket, BUCKET)
}

fn translation(p: Vec3) -> Mat4 {
    Mat4::from_translation(p)
}
fn frame(p: Vec3, angle: f32) -> Mat4 {
    translation(p) * Mat4::from_rotation_z(angle)
}
fn span(a: Vec3, b: Vec3, length: f32) -> Mat4 {
    let d = b - a;
    frame(a, d.y.atan2(d.x)) * Mat4::from_scale(v(d.length() / length, 1., 1.))
}
const ROOT_RAM: Vec3 = v(1.13, 1.33, 0.);
const BOOM_EYE: Vec3 = v(2.04, 0.83, 0.);
const DIPPER_RAM: Vec3 = v(2., 1.28, 0.);
const DIPPER_EYE: Vec3 = v(-0.76, 0.10, 0.);
const CURL_RAM: Vec3 = v(-0.22, 0.34, 0.);
const ROCKER_PIN: Vec3 = v(STICK - 0.56, 0., 0.);
const CURL_EYE: Vec3 = v(0.05, 0.4, 0.);
const LINK: f32 = 0.65;
// Each entry holds the cylinder pair's lateral offset, barrel length and
// outer radius. A zero offset means one central cylinder.
const CYLINDERS: [(f32, f32, f32); 3] =
    [(0.348, 1.25, 0.092), (0., 2.20, 0.105), (0., 1.64, 0.084)];

// The two equal-length links meet at the outside intersection of two
// circles. Keeping the rod on that branch prevents it flipping into the arm.
fn knuckle(a: Vec3, b: Vec3) -> Vec3 {
    let d = b - a;
    (a + b) * 0.5
        + v(-d.y, d.x, 0.).normalize_or_zero()
            * (LINK * LINK - 0.25 * d.length_squared()).max(0.).sqrt()
}

pub struct Machine {
    pub parts: Vec<Mesh>,
}
pub const PARTS: usize = 29;
pub fn bucket_frame(p: Pose, tilt: f32) -> Mat4 {
    frame(wrist(p), p.bucket) * Mat4::from_rotation_x(tilt)
}
/// Travel is forward distance in metres. The accumulated yaw in radians
/// must remain continuous through full turns so neither track jumps.
pub fn transforms(p: Pose, slew: f32, travel: f32, turn_distance: f32, tilt: f32) -> [Mat4; PARTS] {
    let mut out = [Mat4::IDENTITY; PARTS];
    let mut parts = out[1..].iter_mut();
    let mut push = |m| *parts.next().unwrap() = m;
    // A point at local z travels z*d(yaw) extra metres. Perfectly
    // periodic straight and curved runs take four groups per track.
    for track in BOTH {
        let distance = travel + track * TRACK_Z * turn_distance;
        let dx = chain(distance).0;
        for side in BOTH {
            let hub = v(side * AXLE, AXLE_Y, 0.);
            push(translation(side * dx * X));
            push(frame(hub, -dx / TRACK_R) * translation(-hub));
            push(frame(hub, -distance / TRACK_R) * translation(-hub));
        }
    }
    let house = Mat4::from_rotation_y(slew);
    let boom = frame(pivot(), p.boom);
    let stick = frame(elbow(p), p.stick);
    let scoop = frame(wrist(p), p.bucket);
    let a = stick.transform_point3(ROCKER_PIN);
    let b = scoop.transform_point3(CURL_EYE);
    let c = knuckle(a, b);
    push(house);
    push(house * boom);
    push(house * stick);
    push(house * bucket_frame(p, tilt));
    push(house * span(a, c, LINK));
    push(house * span(b, c, LINK));
    let mounts = [
        (ROOT_RAM, boom.transform_point3(BOOM_EYE)),
        (
            boom.transform_point3(DIPPER_RAM),
            stick.transform_point3(DIPPER_EYE),
        ),
        (stick.transform_point3(CURL_RAM), c),
    ];
    for ((root, tip), (_, len, _)) in mounts.into_iter().zip(CYLINDERS) {
        let d = tip - root;
        let turn = d.y.atan2(d.x);
        push(house * frame(root, turn));
        push(house * span(root + radial(turn, len), tip, 1.));
    }
    push(
        house
            * span(
                v(0.06, 1.71, 0.),
                boom.transform_point3(v(0.34, 0.59, 0.)),
                1.,
            ),
    );
    push(
        house
            * span(
                boom.transform_point3(v(5.15, 0.59, 0.)),
                stick.transform_point3(v(0.31, 0.36, 0.)),
                1.,
            ),
    );
    push(house * scoop); // tilt coupler
    push(house); // cab glass is drawn last
    debug_assert_eq!(parts.len(), 0);
    out
}

pub fn build() -> Machine {
    let mut parts = vec![part(undercarriage)];
    for track in BOTH {
        for side in BOTH {
            parts.push(part(|p| crawler(p, track, side, false)));
            parts.push(part(|p| crawler(p, track, side, true)));
            parts.push(part(|p| drive(p, track, side)));
        }
    }
    parts.extend([
        part(body),
        part(boom),
        part(stick),
        part(bucket),
        part(|p| link(p, true)),
        part(|p| link(p, false)),
    ]);
    for (offset, len, r) in CYLINDERS {
        parts.push(part(|p| ram(p, offset, len, r, false)));
        parts.push(part(|p| ram(p, offset, len, r, true)));
    }
    parts.push(part(|p| flex(p, true)));
    parts.push(part(|p| flex(p, false)));
    parts.push(part(tilt_coupler));
    parts.push(part(|p| cab(p, true)));
    assert_eq!(parts.len(), PARTS);
    Machine { parts }
}

// RGB in the low bytes. The high byte selects the renderer's BRDF.
type Paint = u32;
const YELLOW: Paint = 0xFFAB16;
const GOLD: Paint = 0xE99410;
const TRIM: Paint = 0x363C42;
const BLACK: Paint = 0x02191C20;
const GRIP: Paint = 0x02292D32;
const TRACK: Paint = 0x054C4944;
const SHOE: Paint = 0x055A544C;
const CONTACT: Paint = 0x06978D7B;
const SHELL: Paint = 0x07413E3A;
const HARDFACE: Paint = 0x08908372;
const PISTON: Paint = 0x09CFD7DA;
const MIRROR: Paint = 0x0AB1C1C9;
const BRAKE: Paint = 0x0BB42014;
const AMBER: Paint = 0x0BFF7913;
const GRILLE: Paint = 0x0C24292B;
const STEEL: Paint = 0x01858988;
const WORN: Paint = 0x01A79982;
const CHROME: Paint = 0x01CCD4D8;
const WHITE: Paint = 0xE5E5DC;
const RED: Paint = 0xBC291B;
const GLASS: Paint = 0x03446773;
const LIGHT: Paint = 0x04FFF1CC;

use fabrication::{part, Part};

pub(crate) mod fabrication {
    use super::*;
    pub(crate) struct Part {
        mesh: Mesh,
        local: Mat4,
    }
    pub(crate) fn part(f: impl FnOnce(&mut Part)) -> Mesh {
        let mut p = Part {
            mesh: Mesh::default(),
            local: Mat4::IDENTITY,
        };
        f(&mut p);
        p.mesh
    }
    impl Part {
        // Flush fasteners. Only the exposed hexagonal face is visible
        // in a recess, so the 384 shoe bolts need four triangles each.
        pub(super) fn hex(&mut self, pos: Vec3, n: Vec3, r: f32, c: Paint) {
            let u = n.any_orthonormal_vector() * r;
            let w = n.cross(u);
            let base = self.mesh.vertices.len() as u32;
            for i in 0..6 {
                let (s, t) = (TAU * i as f32 / 6.).sin_cos();
                self.vert(pos + u * t + w * s, n, c);
            }
            for i in 1..5 {
                self.mesh.indices.extend([base, base + i, base + i + 1]);
            }
        }

        // Rolled edges retain a continuous specular highlight across facets.
        pub(super) fn strip(&mut self, pts: [Vec3; 4], normals: [Vec3; 4], c: Paint) {
            let i = self.mesh.vertices.len() as u32;
            for (p, n) in pts.into_iter().zip(normals) {
                self.vert(p, n, c);
            }
            self.mesh.indices.extend([i, i + 1, i + 2, i, i + 2, i + 3]);
        }

        pub(crate) fn group(&mut self, mat: Mat4, f: impl FnOnce(&mut Self)) {
            let prev = self.local;
            self.local *= mat;
            f(self);
            self.local = prev;
        }
        fn vert(&mut self, pos: Vec3, normal: Vec3, c: Paint) -> u32 {
            let i = self.mesh.vertices.len() as u32;
            self.mesh.vertices.push(Vertex {
                pos: self.local.transform_point3(pos),
                normal: self.local.transform_vector3(normal),
                color: v(
                    (c >> 16 & 255) as f32,
                    (c >> 8 & 255) as f32,
                    (c & 255) as f32,
                ) / 255.,
                material: (c >> 24) as f32,
            });
            i
        }
        pub(crate) fn quad(&mut self, a: Vec3, b: Vec3, c: Vec3, d: Vec3, paint: Paint) {
            let n = (b - a).cross(c - a).normalize();
            let i = self.vert(a, n, paint);
            for p in [b, c, d] {
                self.vert(p, n, paint);
            }
            self.mesh.indices.extend([i, i + 1, i + 2, i, i + 2, i + 3]);
        }
        pub(crate) fn block(&mut self, at: Vec3, size: Vec3, c: Paint) {
            let [x, y, z] = [X * size.x * 0.5, Y * size.y * 0.5, Z * size.z * 0.5];
            for s in BOTH {
                for (p, u, w) in [(x, y, z), (y, z, x), (z, x, y)] {
                    let t = at + s * p;
                    self.quad(
                        t - s * u - w,
                        t + s * u - w,
                        t + s * u + w,
                        t - s * u + w,
                        c,
                    );
                }
            }
        }
        // Closed cylinder with split normals at each rim.
        pub(crate) fn tube(&mut self, a: Vec3, b: Vec3, r: f32, c: Paint, n: u32) {
            let axis = (b - a).normalize();
            let u = axis.any_orthonormal_vector();
            let w = axis.cross(u);
            let base = self.mesh.vertices.len() as u32;
            for j in 0..n {
                let (s, t) = (TAU * j as f32 / n as f32).sin_cos();
                let normal = u * t + w * s;
                let d = r * normal;
                self.vert(a + d, normal, c);
                self.vert(b + d, normal, c);
                self.vert(a + d, -axis, c);
                self.vert(b + d, axis, c);
                let i = base + 4 * j;
                let k = base + 4 * ((j + 1) % n);
                self.mesh.indices.extend([i, k, k + 1, i, k + 1, i + 1]);
                if j > 0 && j < n - 1 {
                    self.mesh
                        .indices
                        .extend([base + 2, k + 2, i + 2, base + 3, i + 3, k + 3]);
                }
            }
        }
        pub(crate) fn disc(&mut self, at: Vec3, r: f32, width: f32, c: Paint, n: u32) {
            let off = Z * (0.5 * width);
            self.tube(at - off, at + off, r, c, n);
        }
        // Continuous swept tube with mitred joints, used for cables and rails.
        pub(crate) fn pipe(&mut self, pts: &[Vec3], r: f32, c: Paint, n: u32) {
            let mut u = (pts[1] - pts[0]).normalize().any_orthonormal_vector();
            for (j, &pt) in pts.iter().enumerate() {
                let incoming = pt - pts[j.saturating_sub(1)];
                let outgoing = pts[(j + 1).min(pts.len() - 1)] - pt;
                let t = (incoming.normalize_or_zero() + outgoing.normalize_or_zero()).normalize();
                let w = t.cross(u).normalize();
                u = w.cross(t);
                let base = self.mesh.vertices.len() as u32;
                for k in 0..n {
                    let (s, co) = (TAU * k as f32 / n as f32).sin_cos();
                    let normal = u * co + w * s;
                    self.vert(pt + r * normal, normal, c);
                    if j > 0 {
                        let i = base + k;
                        let h = base + (k + 1) % n;
                        self.mesh.indices.extend([i - n, h - n, h, i - n, h, i]);
                    }
                }
            }
        }
        // Cut a plate from an XY outline, apply a rolled bevel and triangulate
        // both caps. Ear clipping preserves concave edges on the arm and scoop.
        pub(crate) fn plate(
            &mut self,
            outline: &[(f32, f32)],
            z: f32,
            width: f32,
            bevel: f32,
            c: Paint,
        ) {
            let mut q: Vec<_> = outline.iter().map(|&(x, y)| vec2(x, y)).collect();
            let n = q.len();
            if (0..n).map(|i| q[i].perp_dot(q[(i + 1) % n])).sum::<f32>() < 0. {
                q.reverse();
            }
            let mut inner = Vec::with_capacity(n);
            for i in 0..n {
                let a = (q[i] - q[(i + n - 1) % n]).normalize();
                let b = (q[(i + 1) % n] - q[i]).normalize();
                inner.push(q[i] + (a + b).perp() * (bevel / (1. + a.dot(b)).max(0.06)));
            }
            let face = width * 0.5;
            let edge = face - bevel;
            for i in 0..n {
                let j = (i + 1) % n;
                self.quad(
                    q[i].extend(z - edge),
                    q[j].extend(z - edge),
                    q[j].extend(z + edge),
                    q[i].extend(z + edge),
                    c,
                );
                if bevel > 0. {
                    for (a, b, d) in [(i, j, 1.), (j, i, -1.)] {
                        self.quad(
                            q[a].extend(z + d * edge),
                            q[b].extend(z + d * edge),
                            inner[b].extend(z + d * face),
                            inner[a].extend(z + d * face),
                            c,
                        );
                    }
                }
            }
            let offset = self.mesh.vertices.len() as u32;
            for p in &inner {
                for s in BOTH {
                    self.vert(p.extend(z + s * face), s * Z, c);
                }
            }
            let mut poly: Vec<_> = (0..n).collect();
            while poly.len() >= 3 {
                let l = poly.len();
                let Some(i) = (0..l).find(|&i| {
                    let [a, b, c] =
                        [poly[(i + l - 1) % l], poly[i], poly[(i + 1) % l]].map(|j| inner[j]);
                    if (b - a).perp_dot(c - a) <= 0. {
                        return false;
                    }
                    poly.iter().all(|&j| {
                        let p = inner[j];
                        p == a
                            || p == b
                            || p == c
                            || (b - a).perp_dot(p - a) < 0.
                            || (c - b).perp_dot(p - b) < 0.
                            || (a - c).perp_dot(p - c) < 0.
                    })
                }) else {
                    panic!("self-intersecting plate {:?}", outline);
                };
                let [a, b, c] = [poly[(i + l - 1) % l], poly[i], poly[(i + 1) % l]]
                    .map(|j| offset + 2 * j as u32);
                self.mesh.indices.extend([a, c, b, a + 1, b + 1, c + 1]);
                poly.remove(i);
            }
        }
        pub(crate) fn panel(&mut self, at: Vec3, size: Vec3, r: f32, c: Paint) {
            let mut path = Vec::with_capacity(20);
            for i in 0..4 {
                let (x, y) = [(1., 1.), (-1., 1.), (-1., -1.), (1., -1.)][i];
                let ctr = at + v(x * (size.x * 0.5 - r), y * (size.y * 0.5 - r), 0.);
                for j in 0..5 {
                    let pt = ctr + radial((i as f32 + j as f32 * 0.25) * FRAC_PI_2, r);
                    path.push((pt.x, pt.y));
                }
            }
            self.plate(&path, at.z, size.z, (r * 0.56).min(size.z * 0.26), c);
        }
        pub(crate) fn deck(&mut self, at: Vec3, size: Vec3, r: f32, c: Paint) {
            self.group(translation(at) * Mat4::from_rotation_x(FRAC_PI_2), |p| {
                p.panel(Vec3::ZERO, size.xzy(), r, c)
            });
        }
    }
}
use glam::Vec3Swizzles;

// The track centreline is a racetrack of two complete semicircles and
// two 17-shoe straights. The leading edge of each pad has three grousers.
const TRACK_R: f32 = 0.431;
const PITCH: f32 = PI * TRACK_R / 7.;
pub const AXLE: f32 = PITCH * 8.5;
const AXLE_Y: f32 = TRACK_R + 0.054;
pub const TRACK_Z: f32 = 1.135;
// Both the geometry and the material coordinates use the same path.
pub fn shoe_frame(side: f32, arc: bool, j: usize) -> Mat4 {
    let t = (j as f32 + 0.5) * PITCH;
    if arc {
        let a = if side > 0. { 0. } else { PI } - t / TRACK_R;
        frame(
            v(side * AXLE, AXLE_Y, 0.) + radial(a + FRAC_PI_2, TRACK_R),
            a,
        )
    } else {
        frame(
            v(side * (t - AXLE), AXLE_Y + side * TRACK_R, 0.),
            if side > 0. { 0. } else { PI },
        )
    }
}
fn chain(distance: f32) -> (f32, i32) {
    let shift = distance + PITCH * 0.5;
    (
        shift.rem_euclid(PITCH) - PITCH * 0.5,
        (shift.div_euclid(PITCH) as i32).rem_euclid(48),
    )
}
pub fn chain_steps(travel: f32, turn: f32) -> [i32; 2] {
    BOTH.map(|s| chain(travel + s * TRACK_Z * turn).1)
}
fn crawler(p: &mut Part, s: f32, side: f32, arc: bool) {
    for j in 0..if arc { 7 } else { 17 } {
        p.group(shoe_frame(side, arc, j), |p| {
            let ctr = Z * TRACK_Z * s;
            p.block(ctr + Y * 0.006, v(0.181, 0.032, 0.638), SHOE);
            // Tapered triple grousers. Their bases are welded onto the pad.
            for x in [-0.073, 0., 0.073] {
                let foot = ctr + X * x + Y * 0.022;
                let tip = foot + Y * 0.032;
                let a = X * 0.014;
                let b = X * 0.007;
                let w = Z * 0.317;
                let t = Z * 0.310;
                p.quad(tip - b - t, tip - b + t, tip + b + t, tip + b - t, CONTACT);
                for d in BOTH {
                    p.quad(
                        foot + d * a - d * w,
                        tip + d * b - d * t,
                        tip + d * b + d * t,
                        foot + d * a + d * w,
                        TRACK,
                    );
                    p.quad(
                        foot - d * a + d * w,
                        foot + d * a + d * w,
                        tip + d * b + d * t,
                        tip - d * b + d * t,
                        SHOE,
                    );
                }
            }
            for k in BOTH {
                let lug = ctr + Z * 0.112 * k;
                p.block(lug - Y * 0.038, v(0.175, 0.065, 0.044), TRACK);
                for sx in BOTH {
                    let head = lug + X * (0.037 * sx);
                    p.hex(head + Y * 0.024, Y, 0.017, CONTACT);
                }
            }
            let pin = ctr + v(0.086, -0.041, 0.);
            p.disc(pin, 0.035, 0.316, 0x05645C51, 8);
            p.hex(pin + s * 0.16 * Z, s * Z, 0.019, CONTACT);
        });
    }
}
fn undercarriage(p: &mut Part) {
    p.deck(v(0., 0.665, 0.), v(1.95, 0.36, 1.94), 0.25, TRIM);
    for s in BOTH {
        for t in BOTH {
            p.group(
                frame(v(0.78 * t, 0.60, 0.82 * s), 0.) * Mat4::from_rotation_y(-s * t * 0.55),
                |p| {
                    p.block(Vec3::ZERO, v(1.15, 0.28, 0.45), TRIM);
                },
            );
        }
        let z = TRACK_Z * s;
        p.plate(
            &[
                (-1.69, 0.55),
                (-1.39, 0.68),
                (-0.82, 0.74),
                (0.89, 0.74),
                (1.41, 0.63),
                (1.65, 0.53),
                (1.6, 0.41),
                (0.84, 0.34),
                (-1.38, 0.34),
            ],
            z,
            0.38,
            0.028,
            TRIM,
        );
        p.block(v(0., 0.409, z + s * 0.161), v(2.62, 0.093, 0.074), 0x46484A);
        for j in -3..=3 {
            let centre = v(j as f32 * 0.392, 0.268, z);
            p.disc(centre, 0.141, 0.233, BLACK, 18);
            p.disc(centre, 0.093, 0.385, TRACK, 16);
            p.disc(centre + s * 0.2 * Z, 0.060, 0.04, TRIM, 12);
            p.disc(centre + s * 0.227 * Z, 0.031, 0.018, STEEL, 6);
        }
        for j in BOTH {
            let point = v(j * 0.78, 0.725, z);
            p.disc(point, 0.126, 0.196, TRACK, 16);
            p.disc(point, 0.078, 0.261, TRIM, 12);
            p.disc(point + Z * 0.137 * s, 0.036, 0.023, CONTACT, 6);
            let guard = v(0.742 * j, 0.34, z + s * 0.17);
            p.block(guard, v(0.243, 0.147, 0.05), TRACK);
            p.block(guard - Y * 0.067, v(0.298, 0.042, 0.076), CONTACT);
            for side in BOTH {
                p.hex(
                    guard + X * 0.078 * side + Z * 0.027 * s,
                    Z * s,
                    0.019,
                    STEEL,
                );
            }
        }
        p.block(
            v(-0.14, 0.55, z + s * 0.19),
            v(1.56, 0.156, 0.014),
            0x4C4D4C,
        );
        for j in 0..7 {
            p.disc(
                v(-0.845 + j as f32 * 0.233, 0.552, z + s * 0.203),
                0.017,
                0.023,
                STEEL,
                6,
            );
        }
        // Two serrated entry steps bolt to the track frame.
        for (x, y) in [(0.15, 0.55), (0.8, 0.71)] {
            p.block(v(x, y, z + s * 0.274), v(0.41, 0.026, 0.18), TRACK);
            for j in 0..11 {
                p.block(
                    v(x - 0.184 + 0.0368 * j as f32, y + 0.016, z + s * 0.277),
                    v(0.012, 0.012, 0.16),
                    STEEL,
                );
            }
            for t in BOTH {
                p.block(
                    v(x + t * 0.184, y - 0.044, z + 0.25 * s),
                    v(0.025, 0.081, 0.167),
                    TRIM,
                );
            }
        }
    }
    for (lo, hi, r, c) in [
        (0.79, 0.871, 0.83, BLACK),
        (0.871, 0.91, 0.85, 0x545353),
        (0.91, 0.957, 0.83, TRACK),
        (0.957, 1.04, 0.92, TRIM),
    ] {
        p.tube(Y * lo, Y * hi, r, c, 56);
    }
    for j in 0..38 {
        let d = radial(j as f32 * TAU / 38., 0.861).xzy();
        p.tube(d + 0.923 * Y, d + 0.966 * Y, 0.021, STEEL, 6);
    }
}
fn drive(p: &mut Part, s: f32, side: f32) {
    let rear = side < 0.;
    let hub = v(side * AXLE, AXLE_Y, TRACK_Z * s);
    p.disc(hub, 0.346, 0.21, TRACK, 28);
    for t in BOTH {
        p.disc(hub + 0.083 * t * Z, 0.365, 0.035, 0x055D5954, 28);
    }
    if rear {
        for j in 0..14 {
            let a = TAU * j as f32 / 14.;
            p.group(frame(hub + radial(a, 0.364), a), |p| {
                p.block(Vec3::ZERO, v(0.081, 0.053, 0.172), TRACK)
            });
        }
    } else {
        // The idler has a recessed web and plain hub, unlike the geared drive.
        p.disc(hub, 0.319, 0.221, 0x05625C52, 28);
        p.disc(hub, 0.289, 0.227, 0x05302D29, 28);
        p.disc(hub, 0.172, 0.285, TRACK, 20);
        p.disc(hub, 0.129, 0.358, 0x055B5449, 18);
        p.disc(hub, 0.071, 0.383, CONTACT, 16);
        for j in 0..8 {
            let a = TAU * j as f32 / 8.;
            p.hex(
                hub + Z * s * 0.182 + radial(a, 0.098),
                Z * s,
                0.013,
                CONTACT,
            );
        }
        return;
    }
    p.disc(hub, 0.279, 0.295, TRACK, 28);
    p.disc(hub + 0.152 * s * Z, 0.246, 0.024, 0x343638, 36);
    p.disc(hub + 0.175 * s * Z, 0.188, 0.064, 0x57534D, 32);
    p.disc(hub + 0.211 * s * Z, 0.155, 0.032, TRACK, 36);
    p.disc(hub + 0.231 * s * Z, 0.123, 0.018, TRIM, 28);
    p.disc(hub + 0.246 * s * Z, 0.059, 0.035, 0x665F55, 20);
    for j in 0..12 {
        let angle = TAU * j as f32 / 12.;
        p.disc(
            hub + 0.237 * s * Z + radial(angle, 0.131),
            0.014,
            0.028,
            STEEL,
            6,
        );
        p.disc(
            hub + 0.163 * s * Z + radial(angle, 0.223),
            0.025,
            0.012,
            BLACK,
            10,
        );
    }
}

// Cast counterweight. The stations describe the rolled top shoulder,
// the recessed seam and the lower sacrificial rub rail in section.
fn counterweight(p: &mut Part) {
    let stations = [
        (1.039, 0.083, -0.7, TRIM),
        (1.092, 0.029, -0.44, TRIM),
        (1.148, 0.007, -0.08, TRIM),
        (1.350, 0.007, 0., TRIM),
        (1.405, 0.018, 0.35, BLACK),
        (1.428, 0.034, 0.15, BLACK),
        (1.445, 0.029, -0.32, GOLD),
        (1.49, 0.004, -0.18, YELLOW),
        (1.584, 0., 0., YELLOW),
        (2.067, 0., 0.04, YELLOW),
        (2.183, 0.012, 0.26, YELLOW),
        (2.246, 0.039, 0.65, YELLOW),
        (2.290, 0.093, 1.8, YELLOW),
        (2.302, 0.152, 6., YELLOW),
    ];
    let mut profile = Vec::new();
    for (x, z, base_angle) in [(-1.944, 0.512, 0.), (-1.944, -0.512, PI)] {
        for i in 0..=20 {
            let a = base_angle + (i as f32) * PI / 20.;
            let (s, c) = a.sin_cos();
            profile.push((v(x, 0., z), v(c, 0., s)));
        }
    }
    let point = |i: usize, j: usize| {
        let (origin, n) = profile[i];
        let (y, inset, slope, _) = stations[j];
        (
            origin + n * (0.877 - inset) + Y * y,
            (n + Y * slope).normalize(),
        )
    };
    for i in 0..profile.len() {
        let k = (i + 1) % profile.len();
        for (j, station) in stations.iter().enumerate().skip(1) {
            let (a, na) = point(i, j - 1);
            let (b, nb) = point(i, j);
            let (c, nc) = point(k, j);
            let (d, nd) = point(k, j - 1);
            p.strip([a, b, c, d], [na, nb, nc, nd], station.3);
        }
    }
    p.deck(v(-1.961, 2.284, 0.), v(1.476, 0.057, 2.556), 0.668, GOLD);
    p.deck(v(-1.966, 1.077, 0.), v(1.611, 0.091, 2.616), 0.675, TRIM);
}

fn body(p: &mut Part) {
    // Rounded ballast, turntable and the horizontal rub rail.
    p.deck(v(-0.58, 1.119, 0.), v(4.22, 0.215, 2.685), 0.29, TRIM);
    counterweight(p);
    p.deck(v(-1.57, 2.319, 0.), v(1.524, 0.092, 2.131), 0.304, TRIM);
    p.deck(
        v(-1.418, 2.386, -0.04),
        v(1.195, 0.132, 1.81),
        0.219,
        0x51575A,
    );
    // Rear service hatch, turn lamps, grille and hazard stripes.
    p.group(
        translation(v(-2.822, 1.89, 0.)) * Mat4::from_rotation_y(-FRAC_PI_2),
        |p| {
            p.panel(Vec3::ZERO, v(0.95, 0.345, 0.033), 0.08, GOLD);
            p.panel(v(0., 0., 0.019), v(0.902, 0.292, 0.028), 0.07, GRILLE);
            for j in -2..=2 {
                p.block(
                    v(0., j as f32 * 0.049, 0.038),
                    v(0.788, 0.021, 0.018),
                    0x626568,
                );
            }
            for s in BOTH {
                let at = v(s * 0.576, 0.208, 0.);
                p.panel(at, v(0.189, 0.15, 0.066), 0.025, TRIM);
                p.block(at + Z * 0.046, v(0.142, 0.088, 0.035), BRAKE);
                p.block(
                    at + Z * 0.065 + X * 0.043 * s,
                    v(0.054, 0.088, 0.017),
                    AMBER,
                );
                p.block(v(0.5 * s, -0.62, 0.001), v(0.225, 0.053, 0.023), RED);
                for j in 0..5 {
                    p.group(
                        frame(v(s * (0.19 + j as f32 * 0.099), -0.275, 0.004), s * 0.51),
                        |p| {
                            p.block(Vec3::ZERO, v(0.051, 0.126, 0.008), BLACK);
                        },
                    );
                }
            }
            p.panel(v(0., -0.41, 0.024), v(0.235, 0.139, 0.129), 0.034, TRIM);
            p.disc(v(0., -0.418, 0.085), 0.049, 0.038, BLACK, 14);
            p.disc(v(0., -0.418, 0.106), 0.034, 0.009, 0x0A26373D, 14);
        },
    );
    for s in BOTH {
        let z = 1.385 * s;
        // Dark service-door reveals remain visible around each painted cover.
        p.panel(
            v(-1.058, 1.747, z - 0.139 * s),
            v(1.616, 1.095, 0.273),
            0.064,
            BLACK,
        );
        for (x, w) in [(-1.48, 0.707), (-0.678, 0.835)] {
            p.panel(
                v(x, 1.754, z - 0.117 * s),
                v(w, 1.051, 0.266),
                0.061,
                YELLOW,
            );
            p.block(
                v(x + 0.236, 1.945, z + 0.018 * s),
                v(0.099, 0.126, 0.023),
                TRIM,
            );
            p.block(
                v(x + 0.236, 1.958, z + 0.032 * s),
                v(0.067, 0.029, 0.015),
                STEEL,
            );
            for y in [1.476, 2.073] {
                p.tube(
                    v(x - w * 0.5, y - 0.053, z + 0.016 * s),
                    v(x - w * 0.5, y + 0.053, z + 0.016 * s),
                    0.018,
                    GOLD,
                    9,
                );
            }
        }
        p.panel(
            v(-1.494, 1.784, z + 0.015 * s),
            v(0.544, 0.794, 0.047),
            0.048,
            TRIM,
        );
        p.panel(
            v(-1.5, 1.785, z + 0.041 * s),
            v(0.5, 0.735, 0.012),
            0.043,
            GRILLE,
        );
        for j in 0..9 {
            p.group(
                frame(v(-1.502, 1.471 + j as f32 * 0.078, z + 0.051 * s), 0.)
                    * Mat4::from_rotation_x(0.44 * s),
                |p| {
                    p.block(Vec3::ZERO, v(0.463, 0.018, 0.046), 0x454947);
                },
            );
        }
        for x in [-2.008, -1.944, -1.88] {
            p.group(frame(v(x, 1.757, z + 0.011 * s), -0.273), |p| {
                p.block(Vec3::ZERO, v(0.039, 0.28, 0.009), TRIM)
            });
        }
        p.plate(
            &[
                (-1.075, 1.321),
                (-0.422, 1.321),
                (-0.298, 1.594),
                (-0.98, 1.594),
            ],
            z + 0.019 * s,
            0.011,
            0.,
            TRIM,
        );
        for j in 0..3 {
            p.block(
                v(-0.84 + j as f32 * 0.097, 1.458, z + 0.026 * s),
                v(0.054, 0.134, 0.009),
                if j == 0 { YELLOW } else { WHITE },
            );
        }
        p.block(v(-0.512, 1.462, z + 0.026 * s), v(0.136, 0.035, 0.01), GOLD);
        p.block(
            v(-1.17, 1.14, z - 0.066 * s),
            v(0.504, 0.054, 0.037),
            0xC64329,
        );
        p.block(v(-1.17, 1.14, z - 0.043 * s), v(0.273, 0.054, 0.011), WHITE);
        p.group(
            translation(v(-2.187, 1.754, s * 1.36)) * Mat4::from_rotation_y(-0.28 * s),
            |p| {
                p.panel(Vec3::ZERO, v(0.171, 0.389, 0.034), 0.043, TRIM);
                p.block(v(0., 0.067, 0.023 * s), v(0.121, 0.168, 0.026), BRAKE);
                p.block(v(0., -0.075, 0.023 * s), v(0.121, 0.087, 0.026), AMBER);
            },
        );
    }
    // Engine, hydraulic reservoir and top vents.
    p.deck(
        v(-0.879, 1.768, 0.),
        v(1.655, 1.114, 2.688),
        0.142,
        0x454A50,
    );
    p.deck(v(0.62, 1.724, 0.901), v(1.838, 0.988, 0.937), 0.156, YELLOW);
    // Sight glass with a graduated level scale and a recessed service step.
    p.group(
        translation(v(1.539, 1.744, 0.9)) * Mat4::from_rotation_y(FRAC_PI_2),
        |p| {
            let gauge = v(-0.185, 0.102, 0.019);
            p.panel(gauge, v(0.124, 0.418, 0.051), 0.042, TRIM);
            p.block(gauge + Z * 0.027, v(0.067, 0.28, 0.013), BLACK);
            p.block(
                gauge + Z * 0.034 - Y * 0.041,
                v(0.037, 0.176, 0.009),
                0xAF5517,
            );
            for i in -3..=3 {
                p.block(
                    gauge + v(0.024, i as f32 * 0.035, 0.039),
                    v(0.028, 0.007, 0.006),
                    WHITE,
                );
            }
            for s in BOTH {
                p.disc(gauge + v(0., 0.17 * s, 0.03), 0.016, 0.025, STEEL, 6);
            }
            p.panel(v(0.076, -0.179, 0.01), v(0.419, 0.205, 0.041), 0.034, GOLD);
            p.panel(v(0.076, -0.179, 0.025), v(0.374, 0.162, 0.021), 0.026, GRIP);
            p.block(v(0.076, -0.248, 0.073), v(0.377, 0.022, 0.113), TRIM);
            for j in -5..=5 {
                p.block(
                    v(0.076 + 0.033 * j as f32, -0.235, 0.076),
                    v(0.014, 0.016, 0.108),
                    STEEL,
                );
            }
            p.block(v(0.191, 0.172, 0.005), v(0.123, 0.169, 0.012), WHITE);
            p.block(v(0.191, 0.222, 0.012), v(0.111, 0.054, 0.007), RED);
            for j in 0..3 {
                p.block(
                    v(0.191, 0.167 - j as f32 * 0.023, 0.012),
                    v(0.095, 0.011, 0.008),
                    TRIM,
                );
            }
        },
    );
    p.deck(v(0.482, 2.224, 0.892), v(1.382, 0.069, 0.848), 0.128, GOLD);
    p.deck(
        v(0.482, 2.261, 0.892),
        v(1.327, 0.037, 0.786),
        0.107,
        YELLOW,
    );
    p.panel(v(0.443, 1.705, 1.376), v(1.29, 0.708, 0.034), 0.074, GOLD);
    p.panel(v(0.443, 1.705, 1.393), v(1.25, 0.668, 0.031), 0.067, YELLOW);
    p.block(v(0.46, 1.774, 1.411), v(0.655, 0.191, 0.013), GRILLE);
    for j in -3..=3 {
        p.block(
            v(0.46 + j as f32 * 0.086, 1.773, 1.426),
            v(0.032, 0.153, 0.022),
            BLACK,
        );
    }
    p.block(v(0.463, 1.561, 1.421), v(0.189, 0.046, 0.039), STEEL);
    for x in [0.269, 0.876] {
        let root = v(x, 2.279, 0.934);
        p.tube(root, root + 0.058 * Y, 0.108, TRIM, 24);
        p.tube(root + 0.058 * Y, root + 0.081 * Y, 0.086, STEEL, 16);
        p.block(root + 0.092 * Y, v(0.053, 0.039, 0.127), GRIP);
    }
    for z in [-0.488, 0.039] {
        p.block(v(-1.43, 2.453, z), v(0.794, 0.028, 0.452), GRILLE);
        for j in -8..=8 {
            p.block(
                v(-1.43 + j as f32 * 0.044, 2.473, z),
                v(0.025, 0.022, 0.429),
                0x747676,
            );
        }
    }
    for s in BOTH {
        let z = s * 1.105;
        p.pipe(
            &[
                v(-1.79, 2.322, z),
                v(-1.79, 2.534, z),
                v(-1.754, 2.58, z),
                v(-1.702, 2.605, z),
                v(-0.673, 2.605, z),
                v(-0.626, 2.587, z),
                v(-0.59, 2.542, z),
                v(-0.59, 2.273, z),
            ],
            0.019,
            TRIM,
            9,
        );
        for x in [-1.79, -0.59] {
            p.tube(v(x, 2.322, z), v(x, 2.39, z), 0.038, BLACK, 10);
        }
    }
    p.pipe(
        &[
            v(-0.37, 2.228, 1.236),
            v(-0.37, 2.715, 1.236),
            v(-0.341, 2.766, 1.236),
            v(-0.258, 2.805, 1.236),
            v(0.518, 2.805, 1.236),
            v(0.573, 2.786, 1.236),
            v(0.614, 2.729, 1.236),
            v(0.614, 2.26, 1.236),
        ],
        0.023,
        TRIM,
        10,
    );
    // Exhaust stack with perforated heat guard and a hollow black outlet.
    let flue = v(-1.127, 2.436, 0.647);
    p.tube(flue, flue + 0.36 * Y, 0.094, GRILLE, 22);
    for j in 0..9 {
        let step = flue + Y * (0.041 + j as f32 * 0.032);
        p.tube(step, step + 0.021 * Y, 0.112, 0x01757267, 20);
    }
    p.pipe(
        &[
            flue + 0.321 * Y,
            flue + 0.495 * Y,
            flue + v(-0.013, 0.544, 0.),
            flue + v(-0.049, 0.577, 0.),
            flue + v(-0.159, 0.619, 0.),
        ],
        0.066,
        TRIM,
        18,
    );
    p.tube(
        flue + v(-0.134, 0.611, 0.),
        flue + v(-0.162, 0.621, 0.),
        0.054,
        BLACK,
        18,
    );
    for s in BOTH {
        p.plate(
            &[
                (-0.052, 1.197),
                (0.233, 1.636),
                (0.378, 1.742),
                (0.537, 1.744),
                (0.714, 1.624),
                (1.189, 1.43),
                (1.322, 1.302),
                (1.336, 1.181),
            ],
            s * 0.256,
            0.085,
            0.014,
            TRIM,
        );
        p.plate(
            &[
                (0.712, 1.193),
                (1.02, 1.429),
                (1.148, 1.459),
                (1.237, 1.409),
                (1.345, 1.195),
            ],
            s * 0.43,
            0.045,
            0.009,
            TRIM,
        );
    }
    pin(p, pivot(), 0.312, 0.128);
    pin(p, ROOT_RAM, 0.46, 0.085);
    cab(p, false);
}

fn pin(p: &mut Part, at: Vec3, half: f32, r: f32) {
    p.disc(at, r, 2. * half, TRIM, 24);
    p.disc(at, r * 0.793, 2. * half + 0.036, STEEL, 24);
    p.disc(at, r * 0.527, 2. * half + 0.056, 0x5D605E, 18);
    for s in BOTH {
        p.disc(at + s * (half + 0.036) * Z, r * 0.227, 0.021, CHROME, 6);
        for j in 0..4 {
            p.disc(
                at + radial((j as f32 + 0.5) * FRAC_PI_2, r * 0.662) + Z * (half + 0.023) * s,
                r * 0.084,
                0.016,
                WORN,
                6,
            );
        }
    }
}
fn lamp(p: &mut Part, at: Vec3) {
    p.group(translation(at) * Mat4::from_rotation_y(FRAC_PI_2), |p| {
        p.panel(Vec3::ZERO, v(0.236, 0.15, 0.131), 0.036, TRIM);
        p.block(0.068 * Z, v(0.205, 0.118, 0.016), BLACK);
        p.block(0.079 * Z, v(0.178, 0.088, 0.012), LIGHT);
        for j in -2..=2 {
            p.block(
                v(0.033 * j as f32, 0., 0.086),
                v(0.004, 0.086, 0.005),
                WHITE,
            );
        }
    });
}

fn cab(p: &mut Part, glass: bool) {
    const ZC: f32 = -0.925;
    p.group(translation(Z * ZC), |p| {
        if glass {
            for s in BOTH {
                let d = 0.429 * s;
                for [a, b, c, e] in [
                    [
                        v(-0.116, 1.916, d),
                        v(1.582, 1.75, d),
                        v(1.367, 2.934, d),
                        v(-0.116, 2.934, d),
                    ],
                    [
                        v(0.944, 1.579, d),
                        v(1.56, 1.492, d),
                        v(1.582, 1.75, d),
                        v(0.944, 1.812, d),
                    ],
                ] {
                    if s > 0. {
                        p.quad(a, b, c, e, GLASS);
                    } else {
                        p.quad(e, c, b, a, GLASS);
                    }
                }
            }
            p.quad(
                v(1.604, 1.471, 0.414),
                v(1.604, 1.471, -0.414),
                v(1.603, 1.925, -0.414),
                v(1.603, 1.925, 0.414),
                GLASS,
            );
            p.quad(
                v(1.603, 1.925, 0.414),
                v(1.603, 1.925, -0.414),
                v(1.397, 2.938, -0.414),
                v(1.397, 2.938, 0.414),
                GLASS,
            );
            p.quad(
                v(-0.165, 2.117, 0.414),
                v(-0.165, 2.896, 0.414),
                v(-0.165, 2.896, -0.414),
                v(-0.165, 2.117, -0.414),
                GLASS,
            );
            p.quad(
                v(0.36, 2.984, -0.305),
                v(0.36, 2.984, 0.305),
                v(1.048, 2.984, 0.305),
                v(1.048, 2.984, -0.305),
                GLASS,
            );
            return;
        }
        p.deck(v(0.701, 1.307, 0.), v(1.873, 0.204, 0.96), 0.079, TRIM);
        p.deck(v(0.714, 1.4, 0.), v(1.826, 0.11, 0.918), 0.036, GRIP);
        p.panel(v(0.718, 1.31, -0.482), v(1.701, 0.132, 0.029), 0.025, GOLD);
        p.block(v(-0.13, 1.782, 0.), v(0.136, 0.724, 0.884), TRIM);
        p.block(v(0.18, 1.498, 0.), v(0.474, 0.19, 0.735), BLACK);
        for s in BOTH {
            let z = s * 0.425;
            // B-pillar and the inclined A-pillar.
            p.plate(
                &[
                    (-0.21, 1.387),
                    (-0.21, 2.793),
                    (-0.19, 2.88),
                    (-0.153, 2.955),
                    (-0.11, 3.),
                    (-0.064, 3.),
                    (-0.074, 1.387),
                ],
                z,
                0.087,
                0.015,
                TRIM,
            );
            p.plate(
                &[
                    (1.552, 1.39),
                    (1.552, 1.914),
                    (1.331, 2.974),
                    (1.418, 2.974),
                    (1.439, 2.921),
                    (1.622, 2.012),
                    (1.631, 1.927),
                    (1.631, 1.39),
                ],
                z,
                0.084,
                0.013,
                TRIM,
            );
            p.plate(
                &[
                    (-0.162, 1.378),
                    (-0.162, 1.947),
                    (0.854, 1.854),
                    (0.971, 1.815),
                    (0.971, 1.581),
                    (1.584, 1.481),
                    (1.584, 1.378),
                ],
                z,
                0.084,
                0.013,
                TRIM,
            );
            p.block(v(0.956, 2.248, z), v(0.046, 1.395, 0.059), TRIM);
            p.block(v(0.457, 2.432, z), v(1.035, 0.031, 0.053), BLACK);
            p.block(v(0.475, 2.394, z), v(0.027, 1.068, 0.043), GRIP);
            p.block(v(0.619, 2.903, z), v(1.506, 0.093, 0.083), TRIM);
            let gasket = z + s * 0.019;
            p.pipe(
                &[
                    v(-0.073, 1.965, gasket),
                    v(-0.047, 2.786, gasket),
                    v(-0.016, 2.834, gasket),
                    v(0.021, 2.854, gasket),
                    v(0.878, 2.854, gasket),
                    v(0.923, 2.823, gasket),
                    v(0.923, 1.857, gasket),
                    v(0.831, 1.842, gasket),
                    v(-0.017, 1.917, gasket),
                    v(-0.073, 1.965, gasket),
                ],
                0.018,
                BLACK,
                8,
            );
            p.block(
                v(0.485, 2.643, gasket + s * 0.019),
                v(0.045, 0.147, 0.024),
                TRIM,
            );
            p.block(
                v(0.482, 2.652, gasket + s * 0.032),
                v(0.029, 0.086, 0.009),
                GRIP,
            );
            p.pipe(
                &[
                    v(0.979, 1.587, gasket),
                    v(1.498, 1.513, gasket),
                    v(1.548, 1.545, gasket),
                    v(1.548, 1.917, gasket),
                    v(1.352, 2.839, gasket),
                    v(1.306, 2.863, gasket),
                    v(0.979, 2.863, gasket),
                ],
                0.017,
                BLACK,
                8,
            );
            p.pipe(
                &[
                    v(1.577, 1.503, s * 0.372),
                    v(1.577, 1.917, s * 0.372),
                    v(1.392, 2.837, s * 0.372),
                    v(1.356, 2.871, s * 0.366),
                    v(1.355, 2.873, 0.),
                ],
                0.014,
                BLACK,
                9,
            );
            p.pipe(
                &[
                    v(1.54, 1.616, s * 0.371),
                    v(1.54, 1.922, s * 0.371),
                    v(1.346, 2.848, s * 0.371),
                ],
                0.009,
                0x535A5C,
                8,
            );
            for h in [1.73, 2.11, 2.644] {
                let x = 1.538 - (h - 1.91_f32).max(0.) * 0.205;
                p.block(v(x, h, s * 0.386), v(0.051, 0.042, 0.044), TRIM);
                p.hex(v(x - 0.027, h, s * 0.372), -X, 0.008, STEEL);
            }
            p.panel(
                v(0.446, 1.626, 0.47 * s),
                v(0.966, 0.383, 0.023),
                0.056,
                BLACK,
            );
            p.panel(
                v(0.446, 1.627, 0.484 * s),
                v(0.93, 0.353, 0.026),
                0.05,
                0x444C52,
            );
            p.panel(
                v(0.695, 1.687, 0.496 * s),
                v(0.25, 0.095, 0.019),
                0.025,
                GRIP,
            );
            p.block(v(0.709, 1.694, 0.511 * s), v(0.176, 0.034, 0.023), STEEL);
            for y in [1.738, 2.78] {
                p.tube(
                    v(-0.046, y - 0.084, 0.48 * s),
                    v(-0.046, y + 0.084, 0.48 * s),
                    0.024,
                    BLACK,
                    10,
                );
            }
            if s < 0. {
                // Step, climbing handrail and split mirror.
                p.block(v(0.48, 1.189, -0.54), v(1.149, 0.048, 0.224), TRIM);
                for i in -10..=10 {
                    p.block(
                        v(0.48 + i as f32 * 0.051, 1.217, -0.546),
                        v(0.029, 0.013, 0.181),
                        STEEL,
                    );
                }
                p.pipe(
                    &[
                        v(0.987, 1.576, -0.449),
                        v(1.036, 1.576, -0.583),
                        v(1.065, 1.624, -0.602),
                        v(1.065, 2.36, -0.602),
                        v(1.037, 2.414, -0.577),
                        v(0.983, 2.414, -0.45),
                    ],
                    0.022,
                    YELLOW,
                    10,
                );
                p.pipe(
                    &[
                        v(1.273, 2.949, -0.425),
                        v(1.381, 2.923, -0.665),
                        v(1.419, 2.89, -0.738),
                        v(1.442, 2.819, -0.746),
                        v(1.442, 2.518, -0.746),
                    ],
                    0.018,
                    TRIM,
                    8,
                );
                p.group(
                    translation(v(1.435, 2.62, -0.783)) * Mat4::from_rotation_y(-1.095),
                    |p| {
                        p.panel(Vec3::ZERO, v(0.185, 0.344, 0.077), 0.043, BLACK);
                        p.panel(0.036 * Z, v(0.156, 0.302, 0.027), 0.033, MIRROR);
                        p.block(v(0., -0.078, 0.053), v(0.149, 0.011, 0.008), TRIM);
                    },
                );
            }
            // Arm rests, control levers, hydraulic travel pedals.
            p.panel(v(0.508, 1.85, 0.29 * s), v(0.49, 0.149, 0.136), 0.047, GRIP);
            p.panel(
                v(0.308, 1.934, 0.29 * s),
                v(0.375, 0.073, 0.152),
                0.026,
                BLACK,
            );
            p.tube(
                v(0.691, 1.924, 0.29 * s),
                v(0.755, 2.07, 0.275 * s),
                0.022,
                STEEL,
                8,
            );
            p.tube(
                v(0.755, 2.065, 0.275 * s),
                v(0.767, 2.175, 0.275 * s),
                0.04,
                GRIP,
                10,
            );
            p.disc(v(0.766, 2.153, 0.275 * s), 0.019, 0.089, RED, 10);
            p.group(frame(v(1.096, 1.513, 0.121 * s), 0.27), |p| {
                p.block(Vec3::ZERO, v(0.27, 0.066, 0.136), TRIM);
                for i in -2..=2 {
                    p.block(v(0.052 * i as f32, 0.031, 0.), v(0.016, 0.018, 0.128), GRIP);
                }
            });
            p.pipe(
                &[
                    v(1.186, 1.483, 0.137 * s),
                    v(1.078, 1.837, 0.137 * s),
                    v(0.983, 1.973, 0.137 * s),
                ],
                0.014,
                STEEL,
                7,
            );
            p.tube(
                v(0.982, 1.97, 0.137 * s),
                v(0.932, 2.061, 0.137 * s),
                0.027,
                BLACK,
                9,
            );
        }
        p.block(v(1.592, 1.442, 0.), v(0.118, 0.123, 0.861), TRIM);
        p.block(v(1.601, 1.93, 0.), v(0.061, 0.039, 0.841), TRIM);
        p.block(v(1.57, 1.916, 0.), v(0.028, 0.024, 0.819), BLACK);
        p.block(v(1.553, 1.928, 0.), v(0.013, 0.009, 0.806), 0x525C62);
        p.block(v(1.386, 2.914, 0.), v(0.122, 0.088, 0.872), TRIM);
        p.block(v(-0.146, 2.894, 0.), v(0.107, 0.103, 0.872), TRIM);
        for s in BOTH {
            p.panel(
                v(1.338, 2.898, s * 0.235),
                v(0.067, 0.091, 0.077),
                0.019,
                GRIP,
            );
            p.tube(
                v(1.312, 2.897, s * 0.235),
                v(1.297, 2.897, s * 0.235),
                0.018,
                STEEL,
                6,
            );
            p.pipe(
                &[
                    v(1.558, 1.932, s * 0.285),
                    v(1.534, 1.932, s * 0.285),
                    v(1.508, 1.96, s * 0.259),
                    v(1.508, 1.96, s * 0.155),
                    v(1.534, 1.932, s * 0.128),
                    v(1.558, 1.932, s * 0.128),
                ],
                0.009,
                GRIP,
                7,
            );
        }
        // Panoramic sunroof, lamp pods and amber beacon.
        for s in BOTH {
            p.deck(
                v(0.644, 2.974, 0.398 * s),
                v(1.657, 0.128, 0.202),
                0.053,
                TRIM,
            );
            lamp(p, v(1.388, 3.039, 0.341 * s));
            p.pipe(
                &[
                    v(-0.1, 3.012, 0.476 * s),
                    v(0.21, 3.026, 0.488 * s),
                    v(1.244, 3.026, 0.488 * s),
                    v(1.398, 3.008, 0.457 * s),
                ],
                0.016,
                BLACK,
                8,
            );
        }
        p.deck(v(0.062, 2.974, 0.), v(0.511, 0.128, 0.876), 0.073, TRIM);
        p.deck(v(1.239, 2.974, 0.), v(0.403, 0.128, 0.885), 0.071, TRIM);
        p.deck(v(1.323, 2.985, 0.), v(0.361, 0.039, 0.978), 0.059, 0x444B50);
        p.block(v(0.339, 2.979, 0.), v(0.067, 0.088, 0.641), BLACK);
        for j in 0..6 {
            let start = v(0.398 + 0.121 * j as f32, 3.028, -0.312);
            p.tube(start, start + 0.624 * Z, 0.011, TRIM, 8);
        }
        p.tube(
            v(-0.034, 3.029, 0.227),
            v(-0.034, 3.096, 0.227),
            0.087,
            BLACK,
            18,
        );
        p.tube(
            v(-0.034, 3.096, 0.227),
            v(-0.034, 3.209, 0.227),
            0.073,
            AMBER,
            20,
        );
        p.tube(
            v(-0.034, 3.139, 0.227),
            v(-0.034, 3.167, 0.227),
            0.074,
            0x0BFFBA33,
            20,
        );
        p.tube(
            v(0.017, 3.025, -0.201),
            v(-0.118, 3.537, -0.201),
            0.008,
            GRIP,
            7,
        );
        // Park the articulated wiper at the left post, clear of the teeth.
        p.tube(
            v(1.602, 1.93, -0.271),
            v(1.672, 1.93, -0.271),
            0.029,
            TRIM,
            12,
        );
        p.pipe(
            &[
                v(1.662, 1.932, -0.271),
                v(1.632, 2.042, -0.308),
                v(1.55, 2.426, -0.336),
                v(1.523, 2.456, -0.329),
            ],
            0.008,
            TRIM,
            8,
        );
        p.group(frame(v(1.513, 2.456, -0.329), 0.2), |p| {
            p.block(Vec3::ZERO, v(0.012, 0.715, 0.011), BLACK);
            p.block(v(0.008, 0., 0.), v(0.011, 0.64, 0.015), 0x394147);
            p.block(v(0.017, 0., 0.), v(0.022, 0.071, 0.022), GRIP);
            for h in BOTH {
                p.pipe(
                    &[
                        v(0.019, h * 0.025, 0.),
                        v(0.027, h * 0.071, 0.),
                        v(0.011, h * 0.191, 0.),
                    ],
                    0.005,
                    TRIM,
                    6,
                );
            }
        });
        // Suspended operator seat and right-hand display.
        p.deck(v(0.426, 1.576, 0.), v(0.465, 0.232, 0.366), 0.063, TRIM);
        p.panel(v(0.457, 1.744, 0.), v(0.603, 0.175, 0.449), 0.063, GRIP);
        p.group(frame(v(0.183, 2.078, 0.), 0.125), |p| {
            p.panel(Vec3::ZERO, v(0.176, 0.743, 0.471), 0.068, GRIP);
            p.panel(
                v(0.078, 0.039, 0.),
                v(0.07, 0.554, 0.322),
                0.025,
                0x02495158,
            );
            p.panel(v(0., 0.467, 0.), v(0.151, 0.215, 0.334), 0.067, GRIP);
        });
        p.group(frame(v(1.245, 2.108, 0.29), -0.244), |p| {
            p.panel(Vec3::ZERO, v(0.103, 0.242, 0.175), 0.026, BLACK);
            p.block(v(-0.054, 0.01, 0.), v(0.015, 0.172, 0.137), 0x526F7B);
            for s in BOTH {
                p.block(v(-0.05, 0.006, s * 0.076), v(0.019, 0.181, 0.009), TRIM);
                for t in BOTH {
                    p.hex(v(-0.052, 0.098 * t, 0.073 * s), -X, 0.005, STEEL);
                }
            }
            p.block(v(-0.052, -0.093, 0.), v(0.011, 0.026, 0.13), TRIM);
            for j in -2..=2 {
                p.tube(
                    v(-0.056, -0.093, 0.024 * j as f32),
                    v(-0.061, -0.093, 0.024 * j as f32),
                    0.009,
                    GRIP,
                    8,
                );
                p.block(
                    v(-0.062, -0.093, 0.024 * j as f32),
                    v(0.002, 0.003, 0.008),
                    if j == 2 { YELLOW } else { WHITE },
                );
            }
            p.tube(-0.137 * Y, -0.364 * Y, 0.021, TRIM, 8);
            p.tube(-0.137 * Y, -0.177 * Y, 0.034, GRIP, 10);
            p.pipe(
                &[
                    v(0.041, -0.068, 0.046),
                    v(0.08, -0.102, 0.085),
                    v(0.079, -0.18, 0.098),
                    v(0.041, -0.279, 0.104),
                    v(0.023, -0.396, 0.101),
                ],
                0.008,
                BLACK,
                7,
            );
        });
    });
}

fn boom(p: &mut Part) {
    let shape = &[
        (-0.186, -0.094),
        (-0.143, -0.183),
        (-0.02, -0.228),
        (0.148, -0.202),
        (0.478, -0.082),
        (1.24, 0.283),
        (1.54, 0.404),
        (1.76, 0.46),
        (2.05, 0.478),
        (2.42, 0.461),
        (2.78, 0.417),
        (4.42, 0.109),
        (5.09, -0.038),
        (5.443, -0.137),
        (5.675, -0.168),
        (5.766, -0.116),
        (5.813, -0.041),
        (5.81, 0.062),
        (5.768, 0.137),
        (5.697, 0.179),
        (5.426, 0.245),
        (4.793, 0.448),
        (3.277, 0.952),
        (2.667, 1.151),
        (2.372, 1.219),
        (2.091, 1.242),
        (1.836, 1.241),
        (1.58, 1.187),
        (1.309, 1.092),
        (0.941, 0.899),
        (0.51, 0.61),
        (0.038, 0.264),
        (-0.142, 0.129),
        (-0.188, 0.056),
    ];
    p.plate(shape, 0., 0.409, 0.027, YELLOW);
    for s in BOTH {
        let z = 0.207 * s;
        // Reinforcement cheek around the heel and lift pivot.
        p.plate(
            &[
                (-0.168, -0.071),
                (-0.089, -0.159),
                (0.015, -0.183),
                (0.293, -0.095),
                (0.843, 0.235),
                (0.68, 0.619),
                (0.052, 0.228),
                (-0.14, 0.097),
            ],
            z,
            0.026,
            0.008,
            GOLD,
        );
        p.plate(
            &[
                (1.303, 0.515),
                (1.733, 0.576),
                (2.184, 0.578),
                (2.537, 0.755),
                (2.91, 0.928),
                (2.38, 1.122),
                (1.852, 1.154),
                (1.606, 1.083),
            ],
            z,
            0.039,
            0.008,
            GOLD,
        );
        p.plate(
            &[
                (4.941, 0.047),
                (5.51, -0.103),
                (5.674, -0.133),
                (5.768, -0.059),
                (5.777, 0.068),
                (5.681, 0.147),
                (5.052, 0.319),
            ],
            z,
            0.034,
            0.009,
            GOLD,
        );
        p.plate(
            &[
                (1.614, 1.157),
                (1.873, 1.393),
                (1.959, 1.434),
                (2.062, 1.434),
                (2.151, 1.381),
                (2.41, 1.156),
            ],
            s * 0.139,
            0.068,
            0.011,
            YELLOW,
        );
        p.plate(
            &[
                (2.814, 0.671),
                (3.677, 0.527),
                (4.222, 0.409),
                (4.439, 0.496),
                (3.002, 0.936),
            ],
            z,
            0.014,
            0.,
            TRIM,
        );
        for j in 0..3 {
            let at = v(
                3.127 + j as f32 * 0.122,
                0.784 - j as f32 * 0.036,
                0.219 * s,
            );
            p.group(frame(at, -0.692), |p| {
                p.block(
                    Vec3::ZERO,
                    v(0.069, 0.145, 0.009),
                    if j == 0 { YELLOW } else { WHITE },
                )
            });
        }
        // Auxiliary hydraulic line runs along each side, fixed with saddles.
        let line = z + s * 0.035;
        p.pipe(
            &[
                v(0.257, 0.248, line),
                v(0.739, 0.581, line),
                v(1.232, 0.814, line),
                v(1.481, 0.868, line),
                v(1.564, 0.914, line),
                v(1.652, 1.086, line),
                v(1.75, 1.134, line),
                v(2.291, 1.135, line),
                v(2.646, 1.065, line),
                v(3.93, 0.656, line),
                v(4.361, 0.516, line),
                v(4.682, 0.408, line),
                v(5.283, 0.211, line),
            ],
            0.018,
            TRIM,
            8,
        );
        for (x, y) in [
            (0.65, 0.517),
            (1.414, 0.854),
            (2.542, 1.085),
            (3.86, 0.68),
            (4.711, 0.401),
            (5.232, 0.23),
        ] {
            p.block(v(x, y, line), v(0.052, 0.06, 0.076), GOLD);
            p.disc(v(x, y, line + s * 0.04), 0.014, 0.018, STEEL, 6);
        }
        for (x, y, a, l) in [
            (0.733, 0.405, 0.48, 0.386),
            (2.627, 0.86, -0.323, 0.592),
            (4.778, 0.232, -0.324, 0.325),
        ] {
            p.group(frame(v(x, y, z), a), |p| {
                p.block(Vec3::ZERO, v(0.013, l, 0.009), 0xCF8415);
                p.block(v(0.012, 0., 0.), v(0.009, l, 0.009), 0xFFC64A);
            });
        }
        p.block(v(1.176, 0.621, z), v(0.104, 0.154, 0.014), WHITE);
        p.block(v(1.176, 0.665, z + 0.009 * s), v(0.09, 0.046, 0.008), RED);
        for j in 0..3 {
            p.block(
                v(1.17, 0.617 - j as f32 * 0.017, z + 0.009 * s),
                v(0.071, 0.007, 0.008),
                TRIM,
            );
        }
    }
    for j in 0..4 {
        let z = (j as f32 - 1.5) * 0.069;
        p.pipe(
            &[
                v(0.34, 0.59, z),
                v(0.645, 0.818, z),
                v(1.107, 1.106, z),
                v(1.51, 1.27, z),
                v(1.818, 1.321, z),
                v(2.275, 1.312, z),
                v(2.622, 1.209, z),
                v(4.794, 0.502, z),
                v(4.887, 0.505, z),
                v(5.05, 0.573, z),
                v(5.15, 0.59, z),
            ],
            0.024,
            GRIP,
            9,
        );
        p.tube(v(2.62, 1.209, z), v(4.741, 0.519, z), 0.025, 0x016A6B63, 9);
        for (x, y) in [(2.769, 1.161), (4.603, 0.565)] {
            let a = v(x, y, z);
            p.tube(a, a + v(0.054, -0.018, 0.), 0.032, STEEL, 6);
        }
    }
    for (x, y, a) in [
        (0.701, 0.859, 0.58),
        (1.467, 1.249, 0.32),
        (2.719, 1.173, -0.31),
        (3.559, 0.905, -0.31),
        (4.77, 0.514, -0.31),
    ] {
        p.group(frame(v(x, y, 0.), a), |p| {
            p.block(-0.036 * Y, v(0.079, 0.083, 0.349), TRIM);
            p.block(0.029 * Y, v(0.061, 0.026, 0.361), GOLD);
        });
    }
    p.block(v(1.328, 0.157, 0.), v(0.309, 0.124, 0.23), TRIM);
    lamp(p, v(1.453, 0.098, 0.));
    pin(p, BOOM_EYE, 0.456, 0.143);
    pin(p, DIPPER_RAM, 0.194, 0.095);
    pin(p, BOOM * X, 0.258, 0.147);
}
fn stick(p: &mut Part) {
    p.plate(
        &[
            (-0.912, 0.033),
            (-0.849, -0.027),
            (-0.201, -0.232),
            (0.042, -0.251),
            (0.476, -0.227),
            (1.427, -0.193),
            (2.19, -0.122),
            (2.806, -0.113),
            (2.966, -0.119),
            (3.036, -0.064),
            (3.053, 0.014),
            (3.029, 0.073),
            (2.984, 0.117),
            (2.523, 0.174),
            (2.19, 0.197),
            (0.732, 0.253),
            (0.244, 0.335),
            (-0.339, 0.355),
            (-0.619, 0.289),
            (-0.836, 0.239),
            (-0.911, 0.152),
        ],
        0.,
        0.272,
        0.018,
        YELLOW,
    );
    for s in BOTH {
        let z = 0.138 * s;
        p.plate(
            &[
                (-0.844, 0.049),
                (-0.20, -0.163),
                (0.622, -0.092),
                (0.775, 0.103),
                (0.047, 0.285),
                (-0.363, 0.319),
                (-0.791, 0.217),
                (-0.867, 0.158),
            ],
            z,
            0.027,
            0.006,
            GOLD,
        );
        p.plate(
            &[
                (1.898, -0.056),
                (2.843, -0.091),
                (2.936, -0.084),
                (3.023, -0.01),
                (2.99, 0.062),
                (2.539, 0.125),
                (2.346, 0.142),
                (2.166, 0.109),
            ],
            z,
            0.036,
            0.006,
            GOLD,
        );
        p.plate(
            &[
                (-0.514, 0.267),
                (-0.325, 0.421),
                (-0.235, 0.458),
                (-0.162, 0.446),
                (0.212, 0.284),
            ],
            s * 0.122,
            0.057,
            0.009,
            YELLOW,
        );
        p.pipe(
            &[
                v(0.31, 0.36, s * 0.1035),
                v(0.372, 0.344, s * 0.157),
                v(0.473, 0.274, z),
                v(0.617, 0.195, z),
                v(1.83, 0.143, z),
                v(2.024, 0.112, z),
                v(2.135, 0.038, z),
                v(2.142, -0.047, s * 0.174),
            ],
            0.017,
            BLACK,
            8,
        );
        for x in [0.65, 1.317, 1.928] {
            p.block(v(x, 0.223 - x * 0.046, z), v(0.05, 0.06, 0.074), GOLD);
        }
        let valve = v(2.143, -0.052, s * 0.168);
        p.block(valve, v(0.108, 0.102, 0.069), TRIM);
        p.disc(valve, 0.034, 0.113, STEEL, 6);
        p.disc(valve, 0.026, 0.13, if s < 0. { RED } else { 0x214A75 }, 8);
        p.pipe(
            &[
                v(0.31, 0.36, s * 0.0345),
                v(0.217, 0.409, s * 0.079),
                v(0.091, 0.437, s * 0.131),
                v(-0.017, 0.424, s * 0.146),
                v(-0.103, 0.364, s * 0.165),
                v(-0.117, 0.302, s * 0.153),
            ],
            0.022,
            GRIP,
            8,
        );
        p.disc(v(-0.117, 0.302, s * 0.14), 0.036, 0.058, STEEL, 6);
        p.group(frame(v(1.178, -0.042, z), -0.035), |p| {
            p.block(Vec3::ZERO, v(0.335, 0.122, 0.009), 0xDB8A0B);
            p.block(v(0., 0., 0.008 * s), v(0.277, 0.095, 0.009), WHITE);
            p.block(v(-0.073, 0., 0.016 * s), v(0.092, 0.081, 0.008), 0xBA3020);
        });
    }
    pin(p, DIPPER_EYE, 0.188, 0.107);
    pin(p, CURL_RAM, 0.178, 0.081);
    pin(p, ROCKER_PIN, 0.246, 0.086);
}
fn link(p: &mut Part, rocker: bool) {
    for s in BOTH {
        let z = s * if rocker { 0.195 } else { 0.119 };
        p.panel(
            v(0.5 * LINK, 0., z),
            v(LINK + 0.155, 0.168, 0.061),
            0.073,
            if rocker { GOLD } else { TRIM },
        );
        p.panel(
            v(0.5 * LINK, 0., z + 0.031 * s),
            v(0.394, 0.082, 0.021),
            0.036,
            if rocker { YELLOW } else { SHELL },
        );
    }
    if rocker {
        pin(p, LINK * X, 0.243, 0.087);
    }
}
fn ram(p: &mut Part, offset: f32, len: f32, r: f32, rod: bool) {
    for s in BOTH {
        if offset == 0. && s < 0. {
            continue;
        }
        let d = Z * offset * s;
        if rod {
            p.tube(d, d + X, r * 0.537, PISTON, 40);
        } else {
            // End faces are hidden by the forged eye and gland.
            p.pipe(&[d, d + X * (len - 0.02)], r, YELLOW, 40);
            for (x, w, radius, c) in [
                (0.069, 0.112, 1.14, GOLD),
                (len - 0.156, 0.013, 1.045, TRIM),
                (len - 0.11, 0.078, 1.078, GOLD),
                (len - 0.057, 0.031, 1.128, YELLOW),
                (len - 0.039, 0.006, 1.114, GRIP),
                (len - 0.019, 0.035, 1.132, TRIM),
                (len + 0.007, 0.018, 0.761, STEEL),
                (len + 0.018, 0.008, 0.648, BLACK),
            ] {
                p.tube(
                    d + X * (x - w * 0.5),
                    d + X * (x + w * 0.5),
                    radius * r,
                    c,
                    36,
                );
            }
            for j in 0..10 {
                let angle = TAU * (j as f32 + 0.5) / 10.;
                let bolt = d + X * len + v(0., angle.cos(), angle.sin()) * r * 0.949;
                p.tube(bolt - X * 0.003, bolt + X * 0.012, 0.011, STEEL, 6);
                p.hex(bolt + X * 0.013, X, 0.005, BLACK);
            }
            for x in [0.104, len - 0.157] {
                let port = d + X * x + Y * r;
                p.block(port, v(0.075, 0.036, 0.058), GOLD);
                p.tube(port + Y * 0.018, port + Y * 0.033, 0.022, WORN, 6);
            }
            p.pipe(
                &[
                    d + X * 0.104,
                    d + X * 0.104 + Y * r,
                    d + X * 0.16 + Y * r * 1.371,
                    d + X * (len - 0.229) + Y * r * 1.371,
                    d + X * (len - 0.153) + Y * r,
                    d + X * (len - 0.153),
                ],
                0.013,
                TRIM,
                8,
            );
            for x in [0.176, len - 0.247] {
                p.tube(
                    d + X * x + Y * r * 1.371,
                    d + X * (x + 0.054) + Y * r * 1.371,
                    0.021,
                    STEEL,
                    6,
                );
            }
        }
    }
}
fn flex(p: &mut Part, base: bool) {
    for j in 0..4 {
        let z = (j as f32 - 1.5) * 0.069;
        let h = if base { 0.154 } else { 0.274 } + (j as f32 - 1.5) * 0.021;
        let pts: Vec<_> = (0..=14)
            .map(|k| {
                let t = k as f32 / 14.;
                v(
                    t,
                    h * (t * PI).sin() + 0.034 * (t * TAU).sin(),
                    z * (1. + 0.54 * (t * PI).sin()),
                )
            })
            .collect();
        p.pipe(&pts, 0.024, GRIP, 9);
        for (a, b) in [(pts[0], pts[1]), (pts[14], pts[13])] {
            p.tube(a, a.lerp(b, 0.541), 0.032, STEEL, 6);
            p.tube(a.lerp(b, 0.54), b, 0.029, WORN, 9);
        }
    }
}

fn tooth(p: &mut Part, z: f32) {
    // Chisel-forged replaceable point. The tip follows the same radius
    // as the dig solver. The flanks narrow from 134 to 76 millimetres.
    let ring = |x: f32, low: f32, high: f32, half: f32, chamfer: f32| {
        let l = low + chamfer;
        let h = high - chamfer;
        let w = half - chamfer;
        [
            (low, -w),
            (low, w),
            (l, half),
            (h, half),
            (high, w),
            (high, -w),
            (h, -half),
            (l, -half),
        ]
        .map(|(y, d)| v(x, y, z + d))
    };
    let sections = [
        ring(1.284, -0.029, 0.13, 0.067, 0.017),
        ring(1.362, -0.031, 0.109, 0.066, 0.015),
        ring(1.423, -0.024, 0.059, 0.049, 0.012),
        ring(BUCKET, -0.009, 0.008, 0.038, 0.004),
    ];
    for (j, pair) in sections.windows(2).enumerate() {
        let a = pair[0];
        let b = pair[1];
        for i in 0..8 {
            let k = (i + 1) % 8;
            let finish = if j == 2 || i % 2 == 1 {
                HARDFACE
            } else if j == 1 {
                0x08776D5C
            } else {
                SHELL
            };
            p.quad(a[i], b[i], b[k], a[k], finish);
        }
    }
    for (j, finish) in [(0, SHELL), (3, HARDFACE)] {
        let q = sections[j];
        for i in [1, 3, 5] {
            if j == 0 {
                p.quad(q[0], q[i], q[i + 1], q[i + 2], finish);
            } else {
                p.quad(q[0], q[i + 2], q[i + 1], q[i], finish);
            }
        }
    }
    p.disc(v(1.321, 0.05, z), 0.021, 0.151, STEEL, 8);
}

fn bucket(p: &mut Part) {
    // Both sides of the rolled back sheet are visible through the mouth.
    // The lip and the outer band follow the same curve as the side plates.
    let shell = [
        (0.173, -0.103),
        (0.101, 0.004),
        (0.055, 0.122),
        (0.043, 0.249),
        (0.061, 0.381),
        (0.107, 0.504),
        (0.168, 0.602),
        (0.252, 0.676),
        (0.364, 0.728),
        (0.487, 0.748),
        (0.597, 0.739),
        (0.699, 0.706),
        (0.786, 0.655),
        (0.879, 0.572),
        (0.978, 0.459),
        (1.154, 0.237),
        (1.267, 0.083),
    ];
    let mut strip = Vec::new();
    for &(x, y) in &shell {
        strip.push((x, y));
    }
    for i in (0..shell.len()).rev() {
        let (x, y) = shell[i];
        let (x0, y0) = shell[i.saturating_sub(1)];
        let (x1, y1) = shell[(i + 1).min(shell.len() - 1)];
        let n = vec2(y1 - y0, x0 - x1).normalize();
        strip.push((x + n.x * 0.049, y + n.y * 0.049));
    }
    p.plate(&strip, 0., 1.17, 0.003, SHELL);
    for s in BOTH {
        let z = 0.586 * s;
        p.plate(&shell, z, 0.05, 0.009, 0x074D4945);
        let weld: Vec<_> = shell[2..]
            .iter()
            .map(|&(x, y)| v(x, y, z + s * 0.016))
            .collect();
        p.pipe(&weld, 0.012, 0x07595449, 7);
        p.plate(
            &[
                (0.163, -0.107),
                (0.325, -0.096),
                (0.707, -0.056),
                (1.267, 0.006),
                (1.288, 0.069),
                (1.226, 0.142),
                (0.474, 0.054),
                (0.218, 0.02),
                (0.12, -0.021),
            ],
            z,
            0.079,
            0.008,
            0x08757168,
        );
        p.plate(
            &[
                (0.094, 0.343),
                (0.157, 0.456),
                (0.285, 0.596),
                (0.447, 0.668),
                (0.617, 0.669),
                (0.742, 0.603),
                (0.846, 0.51),
                (0.906, 0.428),
                (0.729, 0.494),
                (0.528, 0.513),
                (0.322, 0.488),
            ],
            z + s * 0.022,
            0.041,
            0.008,
            0x073E3A34,
        );
        p.plate(
            &[
                (0.03, 0.319),
                (0.05, 0.444),
                (0.101, 0.551),
                (0.181, 0.642),
                (0.264, 0.572),
                (0.172, 0.458),
                (0.138, 0.304),
            ],
            z,
            0.077,
            0.007,
            HARDFACE,
        );
        p.plate(
            &[
                (0.835, -0.031),
                (1.23, 0.006),
                (1.303, 0.056),
                (1.236, 0.184),
                (1.097, 0.252),
                (0.923, 0.163),
            ],
            z,
            0.09,
            0.009,
            0x07665F54,
        );
        for x in [0.224, 0.347, 0.521, 0.69, 0.889, 1.055, 1.188] {
            p.disc(
                v(x, -0.073 + x * 0.103, z + 0.046 * s),
                0.024,
                0.018,
                HARDFACE,
                6,
            );
        }
    }
    // Longitudinal hard-facing strips and the replaceable cutting edge.
    for j in -2..=2 {
        let z = j as f32 * 0.205;
        p.plate(
            &[
                (0.193, 0.597),
                (0.269, 0.703),
                (0.387, 0.755),
                (0.549, 0.771),
                (0.708, 0.74),
                (0.828, 0.654),
                (0.998, 0.47),
                (1.181, 0.239),
                (1.108, 0.248),
                (0.713, 0.616),
                (0.446, 0.673),
            ],
            z,
            0.086,
            0.005,
            0x0872695C,
        );
    }
    p.plate(
        &[
            (1.104, 0.012),
            (1.302, -0.003),
            (1.332, 0.063),
            (1.187, 0.193),
            (1.072, 0.174),
        ],
        0.,
        1.19,
        0.006,
        HARDFACE,
    );
    for j in -2..=2 {
        let z = 0.248 * j as f32;
        p.plate(
            &[
                (1.106, 0.013),
                (1.238, -0.016),
                (1.372, -0.023),
                (1.37, 0.102),
                (1.184, 0.213),
                (1.121, 0.158),
            ],
            z,
            0.131,
            0.014,
            SHELL,
        );
        tooth(p, z);
        p.tube(
            v(1.195, 0.017, z),
            v(1.195, -0.017, z),
            0.027,
            0x08756B5C,
            6,
        );
    }
    // Roll bearing runs coaxially with the centre tooth.
    p.tube(0.034 * X, 0.185 * X, 0.141, SHELL, 18);
    p.tube(0.044 * X, 0.073 * X, 0.152, HARDFACE, 18);
}

fn tilt_coupler(p: &mut Part) {
    // Pin bosses and curl ram stay fixed on the non-tilting carrier.
    for s in BOTH {
        // Quick-attach lugs reach around the wrist, clear of the load.
        p.plate(
            &[
                (-0.106, -0.044),
                (-0.066, -0.099),
                (0.028, -0.106),
                (0.178, -0.046),
                (0.216, 0.04),
                (0.142, 0.252),
                (0.207, 0.457),
                (0.219, 0.543),
                (0.063, 0.524),
                (-0.038, 0.461),
                (-0.079, 0.362),
                (-0.111, 0.05),
            ],
            0.194 * s,
            0.076,
            0.011,
            TRIM,
        );
        p.plate(
            &[
                (0.016, 0.393),
                (0.035, 0.463),
                (0.239, 0.611),
                (0.335, 0.639),
                (0.202, 0.467),
            ],
            0.283 * s,
            0.049,
            0.008,
            SHELL,
        );
    }
    p.tube(-0.098 * X, 0.044 * X, 0.142, TRIM, 18);
    p.tube(-0.116 * X, -0.084 * X, 0.146, SHELL, 18);
    for j in 0..8 {
        let (s, c) = (j as f32 * TAU / 8.).sin_cos();
        let ring = v(0., 0.114 * s, 0.114 * c);
        p.tube(ring - 0.134 * X, ring - 0.113 * X, 0.016, HARDFACE, 6);
    }
    pin(p, Vec3::ZERO, 0.259, 0.095);
    pin(p, CURL_EYE, 0.257, 0.081);
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn model_and_linkage() {
        let machine = build();
        let triangles: usize = machine.parts.iter().map(|m| m.indices.len() / 3).sum();
        println!(
            "excavator: {} draws, {triangles} triangles",
            machine.parts.len()
        );
        assert_eq!(machine.parts.len(), PARTS);
        assert!(triangles <= 77_874);
        for (i, mesh) in machine.parts.iter().enumerate() {
            assert!(mesh.indices.len() % 3 == 0 && !mesh.indices.is_empty());
            for a in &mesh.vertices {
                assert!(
                    a.pos.is_finite() && a.normal.is_normalized(),
                    "malformed part {i}"
                );
            }
            for tri in mesh.indices.as_chunks::<3>().0 {
                let [a, b, c] = [tri[0], tri[1], tri[2]].map(|j| mesh.vertices[j as usize].pos);
                assert!(
                    (b - a).cross(c - a).length_squared() > 1e-16,
                    "degenerate triangle in part {i}"
                );
            }
        }
        for i in -28..36 {
            let t = i as f32;
            let p = Pose {
                boom: 0.4 + 0.012 * t,
                stick: -1.4 + 0.01 * t,
                bucket: -1.9 + 0.044 * t,
            };
            let yaw = t * 0.05;
            let m = transforms(p, yaw, t * 0.081, t * 0.17, t * 0.014);
            assert!(m.iter().all(|mtx| mtx.is_finite()));
            let check = |a: Vec3, b: Vec3| assert!(a.distance(b) < 1e-5);
            let m = &m[13..]; // chassis and two independent six-part tracks
            check(
                m[3].transform_point3(X * BUCKET),
                Mat4::from_rotation_y(yaw).transform_point3(tip(p)),
            );
            check(
                m[4].transform_point3(X * LINK),
                m[5].transform_point3(X * LINK),
            );
            check(
                m[4].transform_point3(Vec3::ZERO),
                m[2].transform_point3(ROCKER_PIN),
            );
            check(
                m[5].transform_point3(Vec3::ZERO),
                m[14].transform_point3(CURL_EYE),
            );
            check(m[11].transform_point3(X), m[4].transform_point3(X * LINK));
        }
    }

    #[test]
    fn chain_materials_follow_their_shoes() {
        for n in -96i32..=96 {
            let advance = n as f32 * PITCH;
            let wrap = n.rem_euclid(48);
            assert_eq!(chain_steps(advance, 0.), [wrap; 2]);
            assert_eq!(
                chain_steps(0., advance / TRACK_Z),
                [(-n).rem_euclid(48), wrap]
            );
            for offset in [-0.499, 0.499] {
                let (dx, step) = chain(advance + offset * PITCH);
                assert_eq!(step, wrap);
                assert!((dx - PITCH * offset).abs() < 0.00001);
            }
        }
    }
    #[test]
    fn tracks_counter_rotate_without_slip() {
        let pose = Pose {
            boom: 0.4,
            stick: -1.4,
            bucket: -1.9,
        };
        for (drive, yaw) in [(0.01, 0.), (0., 0.015), (-0.02, -0.01)] {
            let m = transforms(pose, 0., drive, yaw, 0.);
            for (i, s) in [(1, -1.), (7, 1.)] {
                let advance = drive + s * TRACK_Z * yaw;
                let ground = v(0., 0., s * TRACK_Z);
                let moved = m[i].transform_point3(ground);
                assert!(moved.distance(ground - X * advance) < 1e-6);
                assert!((m[i + 3].w_axis.x - advance).abs() < 1e-6);
                let up = m[i + 2].transform_vector3(Y);
                assert!((up.x - (advance / TRACK_R).sin()).abs() < 1e-6);
            }
        }
    }
}
