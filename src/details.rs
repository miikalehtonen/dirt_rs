use crate::{
    game::Game,
    machine,
    mesh::{Mesh, Vertex},
    terrain::{base, green, hash},
};
use glam::{vec3, Vec3};
fn tri(m: &mut Mesh, pts: [Vec3; 3], n: Vec3, c: Vec3, k: f32) {
    let i = m.vertices.len() as u32;
    for pos in pts {
        m.vertices.push(Vertex {
            pos,
            normal: n,
            color: c,
            material: k,
        });
    }
    m.indices.extend_from_slice(&[i, i + 1, i + 2]);
}
fn stone(m: &mut Mesh, p: Vec3, s: Vec3, c: Vec3, seed: i32) {
    let mut ring = [Vec3::ZERO; 6];
    for (i, q) in ring.iter_mut().enumerate() {
        let a = i as f32 * std::f32::consts::FRAC_PI_3 + seed as f32;
        *q = vec3(a.cos(), hash(seed, i as i32) - 0.55, a.sin())
            * (0.66 + 0.46 * hash(seed + 372, i as i32))
            * s;
    }
    for i in 0..6 {
        for t in [-1., 1.] {
            let (a, b) = (ring[i], ring[(i + 1) % 6]);
            let d = s * vec3(0.13, t * 0.83, 0.18);
            let mut n = (b - a).cross(d - a).normalize_or_zero();
            if n.dot(d) < 0. {
                n = -n;
            }
            tri(m, [p + a, p + b, p + d], n, c, 6.);
        }
    }
}
pub fn rubble() -> Mesh {
    let mut m = Mesh::default();
    for i in 0..5100 {
        let x = hash(i, 55) * 44. - 22.;
        let z = hash(i, 101) * 44. - 22.;
        if x < -11. && z.abs() < 6. || green(x, z) > 0.82 {
            continue;
        }
        let mut s = 0.024 + hash(i, 127).powi(4) * 0.103;
        if x + z * 0.4 > 10. || z.abs() > 11. {
            s *= 3.1;
        }
        if x.abs() < 3. && z.abs() < 1.8 {
            continue;
        }
        let p = vec3(x, base(x, z), z);
        if (p.y - base(x + s, z + s)).abs() > s * 1.35 {
            continue;
        }
        let begin = m.vertices.len();
        stone(
            &mut m,
            p,
            vec3(1., 0.59, 0.74) * s,
            vec3(x, z, 0.71 + 0.6 * hash(i, 7)),
            i,
        );
        for v in &mut m.vertices[begin..] {
            v.material = 8.;
        }
    }
    m
}
const EARTH: f32 = 6.25;

// Each strip spans the inside of the two cheek plates. The last two
// stations meet the cutting edge. Values are in the bucket's wrist frame.
// (x, inner surface of the rolled back sheet, opening)
const PROFILE: [(f32, f32, f32); 19] = [
    (0.10, 0.308, 0.200),
    (0.12, 0.399, 0.108),
    (0.17, 0.512, 0.006),
    (0.225, 0.581, -0.037),
    (0.29, 0.641, -0.035),
    (0.36, 0.679, -0.029),
    (0.43, 0.699, -0.018),
    (0.50, 0.706, -0.011),
    (0.57, 0.699, -0.002),
    (0.64, 0.68, 0.006),
    (0.71, 0.654, 0.014),
    (0.78, 0.61, 0.022),
    (0.85, 0.547, 0.03),
    (0.92, 0.468, 0.034),
    (0.99, 0.382, 0.04),
    (1.06, 0.293, 0.048),
    (1.13, 0.205, 0.053),
    (1.18, 0.15, 0.058),
    (1.225, 0.103, 0.063),
];
const ROWS: usize = 2 * crate::earth::LANES + 1;
const COLS: usize = PROFILE.len();
const DZ: f32 = 1.13 / (ROWS - 1) as f32;

#[derive(Clone, Copy, Default)]
struct Column {
    area: f32,
    room: f32,
    tilt: f32,
    heap: f32,
}

impl Column {
    fn depth(self, level: f32) -> f32 {
        // Soil can heap above the rim only away from the mouth perimeter.
        let above = level + self.tilt;
        (self.room + above.min(0.) + above.max(0.) * self.heap).max(0.)
    }
}

// The volume integrals of the two triangles spanning one strip differ at
// the diagonal. Their weights are (1, 2) and (2, 1) at the two cross sections.
fn edge_volume(depth: &[f32], left: bool) -> f32 {
    let mut v = 0.;
    for i in 0..COLS - 1 {
        let dx = PROFILE[i + 1].0 - PROFILE[i].0;
        v += dx * (depth[i] + depth[i + 1] + depth[if left { i + 1 } else { i }]);
    }
    v * DZ / 6.
}

fn fill_row(columns: &[Column], out: &mut [f32], target: f32) {
    if target <= 0. {
        return;
    }
    let (mut lo, mut hi) = (-3., 4.);
    for _ in 0..21 {
        let h = (lo + hi) * 0.5;
        let volume: f32 = columns.iter().map(|q| q.area * q.depth(h)).sum();
        if volume > target {
            hi = h;
        } else {
            lo = h;
        }
    }
    for (d, col) in out.iter_mut().zip(columns) {
        *d = col.depth((lo + hi) * 0.5);
    }
}

fn lane_depths(
    columns: &[Column; ROWS * COLS],
    lanes: &[f32; crate::earth::LANES],
) -> [f32; ROWS * COLS] {
    let mut depth = [0.; ROWS * COLS];
    // Even rows straddle lane boundaries. The harmonic mean gives a continuous
    // surface without leaking soil into an adjacent empty lane.
    for i in 0..=lanes.len() {
        let k = i * 2 * COLS;
        let amount = if i == 0 {
            lanes[0] * 0.25
        } else if i == lanes.len() {
            lanes[i - 1] * 0.25
        } else {
            let (a, b) = (lanes[i - 1], lanes[i]);
            if a <= 0. || b <= 0. {
                continue;
            }
            (a * b / (a + b)).min(0.7 * a.min(b))
        };
        fill_row(&columns[k..k + COLS], &mut depth[k..k + COLS], amount);
    }
    // Fit each remaining centre row to its measured volume, deducting the
    // exact triangular contributions of the two shared boundary rows.
    for (i, &volume) in lanes.iter().enumerate() {
        let k = (2 * i + 1) * COLS;
        let a = edge_volume(&depth[k - COLS..k], true);
        let b = edge_volume(&depth[k + COLS..k + 2 * COLS], false);
        fill_row(
            &columns[k..k + COLS],
            &mut depth[k..k + COLS],
            volume - a - b,
        );
    }
    depth
}
fn bucket_load(m: &mut Mesh, g: &Game) {
    if g.load() <= 0. {
        return;
    }
    let frame = g.head() * machine::bucket_frame(g.pose, g.tilt);
    // Project gravity into the bucket. Bound the slope as the mouth turns
    // vertical; the simulation transfers the rest to airborne parcels.
    let up = vec3(frame.x_axis.y, frame.y_axis.y, frame.z_axis.y);
    let tilt = (up / (-up.y).max(0.52)).clamp(Vec3::splat(-1.36), Vec3::splat(1.36));
    let mut columns = [Column::default(); ROWS * COLS];
    for j in 0..ROWS {
        let z = j as f32 * DZ - 0.565;
        for (i, &(x, bed, rim)) in PROFILE.iter().enumerate() {
            let k = j * COLS + i;
            let u = (x - PROFILE[0].0).min(PROFILE[COLS - 1].0 - x);
            let edge = (u / 0.28).clamp(0., 1.);
            columns[k].room = bed - rim;
            let roughness = crate::terrain::noise(x * 5., z * 6.) - 0.5;
            columns[k].tilt =
                -tilt.x * (x - 0.65) + roughness * 0.095 + (hash(i as i32, j as i32) - 0.5) * 0.05;
            columns[k].heap =
                (edge * (2. - edge)).sqrt() * (0.95 + 0.10 * hash(i as i32 + 117, j as i32));
            if i + 1 < COLS && j + 1 < ROWS {
                // A linear triangle integrates to its area times the mean
                // of its vertex heights. Account for the shared diagonal.
                let a = (PROFILE[i + 1].0 - x) * DZ / 6.;
                columns[k].area += a;
                columns[k + 1].area += 2. * a;
                columns[k + COLS].area += 2. * a;
                columns[k + COLS + 1].area += a;
            }
        }
    }
    let depth = lane_depths(&columns, &g.bucket.lanes);
    let base = m.vertices.len();
    for (k, &d) in depth.iter().enumerate() {
        let (i, j) = (k % COLS, k / COLS);
        let (x, bed, _) = PROFILE[i];
        let p = vec3(x, bed - d, j as f32 * DZ - 0.565);
        let color = vec3(0.51, 0.353, 0.208) * (0.86 + 0.25 * hash(k as i32, 462));
        m.vertices.push(Vertex {
            pos: frame.transform_point3(p),
            normal: Vec3::ZERO,
            color,
            material: EARTH,
        });
    }
    for j in 0..ROWS - 1 {
        for i in 0..COLS - 1 {
            let k = j * COLS + i;
            for ids in [[k, k + 1, k + COLS], [k + 1, k + COLS + 1, k + COLS]] {
                if ids.iter().all(|&id| depth[id] == 0.) {
                    continue;
                }
                let [a, b, c] = ids.map(|id| m.vertices[base + id].pos);
                let n = (b - a).cross(c - a);
                for id in ids {
                    m.vertices[base + id].normal += n;
                    m.indices.push((base + id) as u32);
                }
            }
        }
    }
    for v in &mut m.vertices[base..] {
        v.normal = v.normal.normalize_or_zero();
    }
    // Close only the exposed portion of a heap above each cheek plate.
    for (row, sign) in [(0, -1.), (ROWS - 1, 1.)] {
        let outer = m.vertices.len();
        let normal = frame.transform_vector3(Vec3::Z * sign);
        let mut open = [false; COLS];
        for (i, &(x, bed, rim)) in PROFILE.iter().enumerate() {
            let k = row * COLS + i;
            open[i] = bed - depth[k] < rim;
            m.vertices.push(Vertex {
                pos: frame.transform_point3(vec3(x, rim.max(bed - depth[k]), sign * 0.565)),
                normal,
                color: m.vertices[base + k].color * 0.84,
                material: EARTH,
            });
        }
        for i in 0..COLS - 1 {
            let a = (base + row * COLS + i) as u32;
            let b = (outer + i) as u32;
            if open[i] {
                m.indices.extend(if sign > 0. {
                    [a, a + 1, b]
                } else {
                    [a, b, a + 1]
                });
            }
            if open[i + 1] {
                m.indices.extend(if sign > 0. {
                    [a + 1, b + 1, b]
                } else {
                    [a + 1, b, b + 1]
                });
            }
        }
    }
}

// One octahedron has volume 4/3 times the product of its three radii.
// Smooth the corner normals and vary their albedo to keep the stream granular.
fn clump(m: &mut Mesh, p: Vec3, axis: [Vec3; 3], radius: f32, color: Vec3) {
    let base = m.vertices.len() as u32;
    for a in axis {
        let n = a.normalize();
        for sign in [-1., 1.] {
            m.vertices.push(Vertex {
                pos: p + a * (radius * sign),
                normal: n * sign,
                color: color * (0.95 + 0.095 * sign),
                material: EARTH,
            });
        }
    }
    for index in [
        2, 0, 4, 1, 2, 4, 3, 1, 4, 0, 3, 4, 0, 2, 5, 2, 1, 5, 1, 3, 5, 3, 0, 5,
    ] {
        m.indices.push(base + index);
    }
}

// A distorted icosahedron sheds smaller grains. Scale by signed tetrahedral
// volume about its centroid, so uneven outlines do not inflate the load.
fn lump(m: &mut Mesh, center: Vec3, axis: [Vec3; 3], volume: f32, tint: Vec3, seed: i32) {
    const F: f32 = (1. + 2.236_068) * 0.5; // golden ratio for the icosahedron
    const POINTS: [[f32; 3]; 12] = [
        [-1., F, 0.],
        [1., F, 0.],
        [-1., -F, 0.],
        [1., -F, 0.],
        [0., -1., F],
        [0., 1., F],
        [0., -1., -F],
        [0., 1., -F],
        [F, 0., -1.],
        [F, 0., 1.],
        [-F, 0., -1.],
        [-F, 0., 1.],
    ];
    const FACES: [[usize; 3]; 20] = [
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    let mut pts = [Vec3::ZERO; 12];
    let mut normals = pts;
    for (i, [x, y, z]) in POINTS.into_iter().enumerate() {
        pts[i] =
            (x * axis[0] + y * axis[1] + z * axis[2]) * (0.66 + 0.67 * hash(seed, i as i32 + 57));
    }
    let base = m.vertices.len() as u32;
    let mut six_v = 0.;
    let mut moment = Vec3::ZERO;
    for face in FACES {
        let [a, b, c] = face.map(|i| pts[i]);
        let n = (b - a).cross(c - a);
        let weight = n.dot(a);
        six_v += weight;
        moment += (a + b + c) * weight;
        for i in face {
            m.indices.push(base + i as u32);
            normals[i] += n;
        }
    }
    let origin = moment / (4. * six_v);
    let scale = (6. * volume / six_v).cbrt();
    for (i, p) in pts.into_iter().enumerate() {
        m.vertices.push(Vertex {
            pos: center + (p - origin) * scale,
            normal: normals[i].normalize(),
            color: tint * (0.79 + 0.37 * hash(seed, i as i32 + 87)),
            material: EARTH,
        });
    }
}

fn falling_soil(m: &mut Mesh, g: &Game) {
    m.vertices.reserve(g.grains.len() * 30);
    m.indices.reserve(g.grains.len() * 132);
    for grain in &g.grains {
        let seed = (grain.seed * 16_777_215.) as i32;
        let rand = |i| hash(seed, i);
        // Spin axes are independent of velocity. The stable parcel seed
        // prevents changes in sort order or a bounce from snapping the pose.
        let spin = glam::Quat::from_rotation_y(rand(0) * std::f32::consts::TAU)
            * glam::Quat::from_rotation_x(rand(1) * std::f32::consts::PI)
            * glam::Quat::from_rotation_z(
                rand(2) * std::f32::consts::TAU + g.elapsed * (rand(3) - 0.5) * 13.,
            );
        let x = spin * Vec3::X;
        let y = spin * Vec3::Y;
        let z = spin * Vec3::Z;
        let wide = 0.76 + 0.51 * rand(4);
        let long = 0.69 + 0.54 * rand(5);
        let axis = [x * wide, y * long, z / (wide * long)];
        let r = grain.volume.cbrt();
        let tint = vec3(0.5, 0.34, 0.199) * (0.76 + 0.48 * rand(6));
        let weights = [
            0.1 + 0.17 * rand(7),
            0.05 + 0.13 * rand(8),
            0.013 + 0.084 * rand(9),
        ];
        let offsets = [
            (x + z * (rand(10) - 0.5)) * (0.45 + 0.58 * rand(11)),
            (y - x * rand(12)) * (0.53 + 0.65 * rand(13)),
            (-z - y * rand(14)) * (0.7 + 0.82 * rand(15)),
        ];
        let mut center = grain.p;
        for (off, w) in offsets.into_iter().zip(weights) {
            center -= off * (r * w);
        }
        let main = grain.volume * (1. - weights.iter().sum::<f32>());
        lump(m, center, axis, main, tint, seed);
        let stretch = 1. + 0.027 * grain.v.length().min(9.);
        for (i, (off, w)) in offsets.into_iter().zip(weights).enumerate() {
            let (s, c) = (rand(17 + i as i32) * std::f32::consts::TAU).sin_cos();
            let u = axis[i];
            let v = axis[(i + 1) % 3];
            let basis = [
                (u * c + v * s) * stretch,
                (v * c - u * s) / stretch,
                axis[(i + 2) % 3],
            ];
            clump(
                m,
                center + off * r,
                basis,
                (grain.volume * w * 0.75).cbrt(),
                tint * (0.83 + 0.32 * rand(21 + i as i32)),
            );
        }
    }
}

pub fn live(g: &Game, eye: Vec3) -> (Mesh, Mesh) {
    let mut m = Mesh::default();
    let mut smoke = Mesh::default();
    instruments(&mut m, g);
    bucket_load(&mut m, g);
    falling_soil(&mut m, g);
    for (i, v) in g.parts.iter().enumerate() {
        if v.dust {
            let dir = (eye - v.p).normalize();
            let x = dir.cross(Vec3::Y).normalize_or_zero() * v.size * (0.38 + v.time * 0.84);
            let y = x.cross(dir);
            let id = smoke.vertices.len() as u32;
            for (a, b) in [(-1., -1.), (-1., 1.), (1., 1.), (1., -1.)] {
                smoke.vertices.push(Vertex {
                    pos: v.p + a * x + b * y,
                    normal: vec3(a * 0.5 + 0.5, b * 0.5 + 0.5, 0.),
                    color: vec3(0.69, 0.59, 0.48) * (0.86 + v.seed * 0.25),
                    material: 20. + 0.38 * (1. - v.time / 2.1).max(0.),
                });
            }
            smoke
                .indices
                .extend_from_slice(&[id, id + 1, id + 2, id + 2, id + 3, id]);
        } else {
            let size = v.size * ((3.3 - v.time) * 2.5).clamp(0., 1.);
            stone(
                &mut m,
                v.p,
                Vec3::splat(size),
                Vec3::splat(0.68 + 0.45 * v.seed),
                i as i32,
            );
        }
    }
    (m, smoke)
}

// The display is mounted on the right console. Its three bars follow load,
// hydraulic demand and ground speed. The digits show bucket litres.
fn instruments(m: &mut Mesh, g: &Game) {
    let frame = g.head()
        * glam::Mat4::from_translation(vec3(1.245, 2.108, -0.635))
        * glam::Mat4::from_rotation_z(-0.244);
    let mut rect = |x: f32, y: f32, w: f32, h: f32, c: Vec3| {
        let p = |u: f32, v: f32| {
            frame.transform_point3(vec3(-0.062, 0.096 - v * 0.001, -0.0685 + u * 0.001))
        };
        let n = frame.transform_vector3(-Vec3::X);
        let (a, b, d, e) = (p(x, y), p(x + w, y), p(x + w, y + h), p(x, y + h));
        tri(m, [a, b, d], n, c, 4.);
        tri(m, [d, e, a], n, c, 4.);
    };
    let white = vec3(0.86, 0.93, 0.97);
    let amber = vec3(1., 0.74, 0.22);
    let blue = vec3(0.21, 0.77, 0.95);
    rect(9., 10., 119., 3., amber);
    let liters = (g.load() * 1000.).round() as u32;
    for (i, power) in [1000, 100, 10, 1].into_iter().enumerate() {
        let x = 11. + i as f32 * 30.;
        let mask = [63, 6, 91, 79, 102, 109, 125, 7, 127, 111][(liters / power % 10) as usize];
        for (j, (u, v, w, h)) in [
            (2., 0., 18., 3.),
            (19., 2., 3., 17.),
            (19., 22., 3., 17.),
            (2., 39., 18., 3.),
            (0., 22., 3., 17.),
            (0., 2., 3., 17.),
            (2., 19.5, 18., 3.),
        ]
        .into_iter()
        .enumerate()
        {
            if mask & (1 << j) != 0 {
                rect(x + u, 23. + v, w, h, white);
            }
        }
    }
    for (row, (value, color)) in [
        (g.load() / crate::game::CAP, blue),
        (g.hydraulic, white),
        (g.speed.abs() / crate::game::DRIVE_SPEED, amber),
    ]
    .into_iter()
    .enumerate()
    {
        for j in 0..14 {
            let c = if j as f32 + 0.5 < value * 14. {
                color
            } else {
                vec3(0.26, 0.36, 0.40)
            };
            rect(10. + j as f32 * 8.5, 85. + row as f32 * 26., 6., 14., c);
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn visible_bucket_matches_load_before_and_during_tipping() {
        let mut g = Game::new();
        for angle in [-3.04, -2.16, -1.23] {
            g.pose.bucket = angle;
            let inverse = (g.head()
                * glam::Mat4::from_translation(machine::wrist(g.pose))
                * glam::Mat4::from_rotation_z(angle))
            .inverse();
            for load in [0.0, 0.008, 0.2, 0.59, crate::game::CAP] {
                g.bucket = crate::earth::Bucket::uniform(load);
                let mut m = Mesh::default();
                bucket_load(&mut m, &g);
                let mut volume = 0.;
                for tri in m.indices.as_chunks::<3>().0 {
                    let [a, b, c] = tri.map(|i| {
                        let v = m.vertices[i as usize];
                        assert!(v.normal.is_normalized());
                        let p = inverse.transform_point3(v.pos);
                        let depth = PROFILE[i as usize % COLS].1 - p.y;
                        assert!(depth >= -0.00001);
                        vec3(p.x, depth, p.z)
                    });
                    let area = (b - a).cross(c - a).y.abs() * 0.5;
                    volume += area * (a.y + b.y + c.y) / 3.;
                }
                assert!(
                    (volume - load).abs() < 0.00002,
                    "angle={angle} load={load} rendered={volume}"
                );
            }
        }
    }

    #[test]
    fn small_corner_load_occupies_only_the_cut_lane() {
        let mut g = Game::new();
        for corner in [0, crate::earth::LANES - 1] {
            g.bucket = crate::earth::Bucket::default();
            g.bucket.lanes[corner] = 0.011;
            for angle in [-3.04, -1.23] {
                g.pose.bucket = angle;
                let inv = (g.head()
                    * glam::Mat4::from_translation(machine::wrist(g.pose))
                    * glam::Mat4::from_rotation_z(angle))
                .inverse();
                let mut m = Mesh::default();
                bucket_load(&mut m, &g);
                let mut volume = 0.;
                for tri in m.indices.as_chunks::<3>().0 {
                    let [a, b, c] = tri.map(|i| {
                        let p = inv.transform_point3(m.vertices[i as usize].pos);
                        let lo = -0.565 + 2. * corner as f32 * DZ;
                        assert!((lo - 0.00001..=lo + 2. * DZ + 0.00001).contains(&p.z));
                        vec3(p.x, PROFILE[i as usize % COLS].1 - p.y, p.z)
                    });
                    volume += (b - a).cross(c - a).y.abs() * (a.y + b.y + c.y) / 6.;
                }
                assert!((volume - g.load()).abs() < 0.00002);
            }
        }
    }
}
