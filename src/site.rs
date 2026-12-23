//! Stationary equipment at the road junction.
use crate::{
    machine::fabrication::{part, Part},
    mesh::Mesh,
    terrain::base,
};
use glam::{vec2, vec3 as v, Mat4, Vec2, Vec3};
use std::f32::consts::{FRAC_PI_2, PI, TAU};
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const BOTH: [f32; 2] = [-1., 1.];
const IRON: u32 = 0x343B40;
const BLACK: u32 = 0x021F2427;
const WOOD: u32 = 0x0278684E;
const CREAM: u32 = 0xE2DFCF;
const ZINC: u32 = 0x01929C9F;
const WINDOW: u32 = 0x073D5963;
const CONCRETE: u32 = 0x0286847B;
const VERMILION: u32 = 0xDB4A1A;
pub const CABIN: Vec2 = vec2(-14.36, 3.38);
pub const TANK: Vec2 = vec2(-14.24, -4.76);
fn cabin_frame() -> Mat4 {
    frame(at(CABIN.x, CABIN.y), -1.38)
}

fn frame(centre: Vec3, angle: f32) -> Mat4 {
    Mat4::from_translation(centre) * Mat4::from_rotation_y(angle)
}
fn at(x: f32, z: f32) -> Vec3 {
    v(x, base(x, z), z)
}

pub fn build() -> Mesh {
    part(|p| {
        p.group(cabin_frame(), hut);
        p.group(frame(at(TANK.x, TANK.y), -1.22), tank);
        for (x, z) in [
            (-12.29, -6.47),
            (-12.42, -3.54),
            (-12.01, 0.57),
            (-11.82, 1.77),
        ] {
            p.group(frame(at(x, z), x * 3.1), cone);
        }
        power_line(p);
    })
}

fn hut(p: &mut Part) {
    // Board-and-batten siding over a pair of steel skids.
    p.block(Y * 1.564, v(4.81, 2.519, 2.46), 0x782C24);
    for s in BOTH {
        for x in [-2.03, 0., 2.03] {
            p.block(v(x, 0.015, 0.914 * s), v(0.488, 0.462, 0.387), CONCRETE);
        }
        p.block(v(0., 0.261, 0.914 * s), v(4.963, 0.128, 0.145), IRON);
        p.block(v(0., 0.308, 1.216 * s), v(4.846, 0.137, 0.106), 0x4F4A42);
        for (length, steps, angle, offset) in [(4.80, 28, 0., 1.232), (2.46, 15, FRAC_PI_2, 2.405)]
        {
            let turn = if s < 0. { angle } else { PI + angle };
            let sign = if angle == 0. { Z } else { X };
            p.group(frame(s * sign * offset, turn), |p| {
                let pitch = length / steps as f32;
                for i in 0..steps {
                    let x = (i as f32 + 0.5) * pitch - length * 0.5;
                    let red = [0x96372A, 0xA13A2B, 0x9E3B2C, 0x993928, 0xA43F30][i % 5];
                    p.block(v(x, 1.579, -0.003), v(pitch - 0.006, 2.382, 0.024), red);
                    p.block(
                        v(x + 0.5 * pitch, 1.578, -0.019),
                        v(0.034, 2.388, 0.031),
                        0xA84130,
                    );
                }
                p.block(v(0., 2.704, -0.046), v(length, 0.136, 0.086), CREAM);
                if angle == 0. {
                    window(p, -1.276, 1.746, 1.274);
                    if s < 0. {
                        door(p);
                    } else {
                        window(p, 1.11, 1.746, 1.274);
                    }
                } else {
                    p.plate(
                        &[(-1.282, 2.759), (1.282, 2.759), (0., 3.235)],
                        0.,
                        0.082,
                        0.,
                        0x97392C,
                    );
                    window(p, 0.137, 1.764, 1.04);
                    p.block(v(0., 2.933, -0.047), v(0.49, 0.218, 0.048), IRON);
                    for i in -2..=2 {
                        p.block(
                            v(0., 2.933 + i as f32 * 0.041, -0.086),
                            v(0.509, 0.024, 0.052),
                            ZINC,
                        );
                    }
                }
            });
        }
        for t in BOTH {
            p.block(v(2.401 * t, 1.578, 1.242 * s), v(0.127, 2.47, 0.137), CREAM);
        }
        // Standing seam roof. Small lips catch highlights along the eaves.
        let angle = s * 0.343;
        p.group(
            Mat4::from_translation(v(0., 2.976, 0.751 * s)) * Mat4::from_rotation_x(angle),
            |p| {
                p.block(Vec3::ZERO, v(5.34, 0.083, 1.623), ZINC);
                for j in -8..=8 {
                    p.block(
                        v(j as f32 * 0.316, 0.059, 0.),
                        v(0.019, 0.046, 1.624),
                        0x01737F83,
                    );
                }
                for t in BOTH {
                    p.block(v(2.627 * t, -0.076, 0.), v(0.073, 0.177, 1.65), CREAM);
                }
                p.block(v(0., -0.069, 0.77 * s), v(5.231, 0.136, 0.082), CREAM);
            },
        );
        p.tube(
            v(-2.659, 2.669, 1.558 * s),
            v(2.658, 2.669, 1.558 * s),
            0.051,
            ZINC,
            9,
        );
        let x = 2.271 * s;
        p.pipe(
            &[
                v(x, 2.669, 1.558 * s),
                v(x, 2.523, 1.558 * s),
                v(x, 2.32, 1.356 * s),
                v(x, 0.466, 1.356 * s),
                v(x, 0.379, 1.42 * s),
                v(x, 0.345, 1.549 * s),
            ],
            0.047,
            ZINC,
            9,
        );
        for y in [0.768, 2.135] {
            p.block(v(x, y, 1.324 * s), v(0.138, 0.037, 0.153), IRON);
        }
    }
    p.tube(v(-2.683, 3.271, 0.), v(2.683, 3.271, 0.), 0.071, ZINC, 10);
    let chimney = v(-1.783, 3.095, 0.417);
    p.block(chimney, v(0.429, 0.203, 0.366), IRON);
    p.tube(chimney, chimney + 0.834 * Y, 0.097, ZINC, 14);
    p.tube(chimney + 0.683 * Y, chimney + 0.816 * Y, 0.091, BLACK, 14);
    p.tube(chimney + 0.818 * Y, chimney + 0.851 * Y, 0.178, IRON, 14);
}
fn window(p: &mut Part, x: f32, y: f32, width: f32) {
    let at = v(x, y, -0.089);
    p.block(at, v(width + 0.133, 1.178, 0.128), CREAM);
    p.block(at - 0.059 * Z, v(width, 0.987, 0.041), IRON);
    p.block(at - 0.081 * Z, v(width - 0.061, 0.928, 0.017), WINDOW);
    p.block(
        at - 0.101 * Z + X * (width * 0.203),
        v(0.051, 0.98, 0.039),
        CREAM,
    );
    p.block(at - 0.101 * Z + 0.193 * Y, v(width, 0.052, 0.04), CREAM);
    p.block(
        at - 0.105 * Z - 0.563 * Y,
        v(width + 0.218, 0.052, 0.182),
        ZINC,
    );
    p.block(
        at - 0.057 * Z + 0.575 * Y,
        v(width + 0.161, 0.079, 0.159),
        CREAM,
    );
}
fn door(p: &mut Part) {
    let centre = v(0.718, 1.43, -0.089);
    p.block(centre, v(1.065, 2.168, 0.135), CREAM);
    p.block(centre - 0.067 * Z, v(0.94, 2.114, 0.033), IRON);
    p.block(centre - 0.087 * Z, v(0.887, 2.063, 0.044), 0xD6D5C9);
    for i in -3..=3 {
        p.block(
            centre + v(i as f32 * 0.115, -0.319, -0.11),
            v(0.008, 1.388, 0.006),
            0xABAFA5,
        );
    }
    p.block(centre + v(0., 0.601, -0.11), v(0.688, 0.545, 0.044), IRON);
    p.block(
        centre + v(0., 0.601, -0.136),
        v(0.632, 0.494, 0.021),
        WINDOW,
    );
    p.block(centre + v(0., -0.936, -0.118), v(0.877, 0.188, 0.021), ZINC);
    p.block(
        centre + v(-0.369, -0.037, -0.138),
        v(0.067, 0.234, 0.036),
        IRON,
    );
    p.pipe(
        &[
            centre + v(-0.373, -0.009, -0.126),
            centre + v(-0.373, -0.009, -0.198),
            centre + v(-0.193, -0.009, -0.198),
        ],
        0.018,
        ZINC,
        7,
    );
    p.block(v(0.716, 2.609, -0.159), v(0.412, 0.173, 0.178), IRON);
    p.block(v(0.716, 2.571, -0.218), v(0.357, 0.108, 0.103), CREAM);
    // Two timber treads, a single handrail and an exterior meter.
    for i in 0..2 {
        let y = 0.33 - i as f32 * 0.169;
        let z = -0.31 - i as f32 * 0.342;
        for s in BOTH {
            p.block(
                v(0.72, y, z + 0.082 * s),
                v(1.417, 0.058, 0.155),
                0x02938469,
            );
            p.block(
                v(0.72 + 0.546 * s, (y - 0.191) * 0.5, z),
                v(0.101, y + 0.135, 0.302),
                WOOD,
            );
        }
    }
    p.pipe(
        &[
            v(1.36, 0.332, -0.213),
            v(1.36, 1.185, -0.213),
            v(1.36, 1.23, -0.243),
            v(1.36, 1.026, -0.722),
            v(1.36, 0.961, -0.755),
            v(1.36, 0.124, -0.755),
        ],
        0.024,
        ZINC,
        8,
    );
    p.block(v(1.819, 1.506, -0.158), v(0.433, 0.582, 0.266), 0x7A8586);
    p.block(v(1.819, 1.506, -0.303), v(0.409, 0.542, 0.048), 0xACB2AF);
    p.block(v(1.827, 1.623, -0.327), v(0.205, 0.118, 0.023), IRON);
    p.block(v(1.827, 1.622, -0.347), v(0.163, 0.088, 0.021), WINDOW);
    for x in [1.73, 1.86] {
        p.tube(v(x, 0.069, -0.143), v(x, 1.341, -0.143), 0.021, BLACK, 7);
    }
}

// Horizontal double-wall tank on a low bund. The rings and the end caps
// keep a curved silhouette even against the brighter yard.
fn tank(p: &mut Part) {
    let centre = 1.008 * Y;
    let green = 0x5C7366;
    p.deck(0.075 * Y, v(3.381, 0.364, 1.643), 0.087, CONCRETE);
    p.deck(0.262 * Y, v(3.111, 0.048, 1.396), 0.051, IRON);
    p.tube(centre - 1.383 * X, centre + 1.383 * X, 0.623, green, 28);
    for s in BOTH {
        p.block(v(0.931 * s, 0.426, 0.), v(0.18, 0.343, 1.188), IRON);
        for (x, r, w, c) in [
            (1.374, 0.655, 0.069, IRON),
            (1.428, 0.597, 0.074, green),
            (1.486, 0.486, 0.049, green),
            (1.523, 0.361, 0.031, green),
            (0.93, 0.654, 0.094, 0x016F7577),
        ] {
            p.tube(
                centre + (x - w * 0.5) * s * X,
                centre + (x + w * 0.5) * s * X,
                r,
                c,
                28,
            );
        }
        let band = v(0.931 * s, 1.009, -0.639);
        p.block(band, v(0.112, 0.263, 0.049), IRON);
        p.block(band - Z * 0.034, v(0.06, 0.189, 0.049), ZINC);
        let cap = v(0.49 * s, 1.591, 0.);
        p.tube(cap, cap + 0.148 * Y, 0.118, IRON, 14);
        p.tube(cap + 0.138 * Y, cap + 0.19 * Y, 0.139, ZINC, 16);
    }
    let top = v(1.131, 1.574, 0.);
    p.pipe(
        &[
            top,
            top + Y * 0.341,
            top + v(0.025, 0.403, 0.),
            top + v(0.092, 0.444, 0.),
            top + v(0.16, 0.422, 0.),
            top + v(0.199, 0.359, 0.),
            top + v(0.199, 0.306, 0.),
        ],
        0.042,
        IRON,
        8,
    );
    let pump = v(-0.281, 1.168, -0.635);
    p.panel(pump, v(0.515, 0.671, 0.342), 0.036, IRON);
    p.panel(pump - 0.152 * Z, v(0.471, 0.611, 0.084), 0.024, 0x9EABAA);
    p.block(pump + v(0., 0.124, -0.194), v(0.341, 0.165, 0.027), BLACK);
    p.block(pump + v(0., 0.124, -0.21), v(0.256, 0.119, 0.021), WINDOW);
    for s in BOTH {
        let q = pump + v(0.099 * s, -0.136, -0.201);
        p.disc(q, 0.057, 0.044, BLACK, 12);
        p.disc(
            q - 0.029 * Z,
            0.041,
            0.039,
            if s < 0. { VERMILION } else { 0x64986D },
            12,
        );
    }
    p.pipe(
        &[
            pump - 0.266 * Y,
            pump + v(0., -0.56, -0.11),
            v(-0.218, 0.529, -0.742),
            v(-0.024, 0.471, -0.759),
            v(0.288, 0.466, -0.757),
            v(0.463, 0.526, -0.739),
            v(0.559, 0.706, -0.735),
            v(0.551, 1.037, -0.709),
            v(0.456, 1.231, -0.667),
            v(0.34, 1.284, -0.658),
        ],
        0.029,
        BLACK,
        8,
    );
    p.panel(v(0.294, 1.241, -0.571), v(0.264, 0.405, 0.122), 0.041, IRON);
    p.block(v(0.238, 1.373, -0.693), v(0.177, 0.056, 0.171), ZINC);
    p.group(
        Mat4::from_translation(v(0.305, 1.211, -0.662)) * Mat4::from_rotation_z(0.398),
        |p| {
            p.panel(Vec3::ZERO, v(0.149, 0.251, 0.086), 0.041, VERMILION);
            p.pipe(
                &[
                    v(0.014, 0.108, 0.),
                    v(0.014, 0.171, 0.),
                    v(-0.081, 0.241, 0.),
                    v(-0.118, 0.241, 0.),
                ],
                0.024,
                ZINC,
                8,
            );
        },
    );
    for x in [-1.501, 1.501] {
        let post = v(x, 0., -0.776);
        p.tube(post, post + 0.881 * Y, 0.069, 0xE2A62D, 12);
        for h in [0.463, 0.691] {
            p.tube(post + h * Y, post + (h + 0.102) * Y, 0.071, BLACK, 12);
        }
    }
}

fn cone(p: &mut Part) {
    p.deck(0.015 * Y, v(0.44, 0.082, 0.44), 0.039, BLACK);
    p.tube(0.049 * Y, 0.076 * Y, 0.173, VERMILION, 15);
    let point = |i: f32, h: f32| {
        let a = i * TAU / 14.;
        v(a.cos(), 0., a.sin()) * (0.168 - 0.21 * h) + Y * h
    };
    for (lo, hi, c) in [
        (0.071, 0.23, VERMILION),
        (0.23, 0.331, CREAM),
        (0.331, 0.451, VERMILION),
        (0.451, 0.543, CREAM),
        (0.543, 0.666, VERMILION),
    ] {
        for i in 0..14 {
            let t = i as f32;
            p.quad(
                point(t, lo),
                point(t, hi),
                point(t + 1., hi),
                point(t + 1., lo),
                c,
            );
        }
    }
    p.tube(0.661 * Y, 0.667 * Y, 0.027, VERMILION, 12);
    p.tube(0.667 * Y, 0.668 * Y, 0.016, IRON, 12);
}

fn cable(p: &mut Part, start: Vec3, end: Vec3, sag: f32, r: f32) {
    let pts: Vec<_> = (0..=18)
        .map(|i| {
            let t = i as f32 / 18.;
            start.lerp(end, t) - Y * (4. * t * (1. - t) * sag)
        })
        .collect();
    p.pipe(&pts, r, BLACK, 6);
}
const POLES: [Vec2; 5] = [
    vec2(-13., -7.15),
    vec2(-32., -6.78),
    vec2(-57., -6.63),
    vec2(-83., -6.15),
    vec2(-111., -6.14),
];
pub fn blocked(pos: Vec2, radius: f32) -> bool {
    let box_hit = |centre: Vec2, angle: f32, size: Vec2| {
        let offset = pos - centre;
        let axis = vec2(angle.cos(), -angle.sin());
        let local = vec2(axis.dot(offset), axis.perp().dot(offset));
        (local.abs() - size).max(Vec2::ZERO).length_squared() < radius * radius
    };
    box_hit(CABIN, -1.38, vec2(2.59, 1.45))
        || box_hit(TANK, -1.22, vec2(1.86, 1.28))
        || POLES
            .iter()
            .any(|&p| p.distance_squared(pos) < (radius + 0.12).powi(2))
}
fn power_line(p: &mut Part) {
    let poles = POLES.map(|p| at(p.x, p.y));
    for (i, &foot) in poles.iter().enumerate() {
        let top = foot + 8.321 * Y;
        p.tube(foot - 0.46 * Y, top, 0.114, 0x026B5744, 12);
        p.tube(top - 0.12 * Y, top + 0.018 * Y, 0.121, IRON, 12);
        p.block(top - 0.253 * Y, v(0.157, 0.162, 2.214), WOOD);
        for s in BOTH {
            p.tube(
                top - 1.172 * Y,
                top - 0.264 * Y + 0.839 * s * Z,
                0.033,
                IRON,
                7,
            );
            p.block(top + s * 0.125 * X - 0.212 * Y, v(0.052, 0.31, 0.397), IRON);
        }
        for z in [-0.91, 0., 0.91] {
            let neck = top + z * Z;
            p.tube(neck - 0.216 * Y, neck + 0.209 * Y, 0.032, IRON, 8);
            for h in [0.016, 0.081, 0.146] {
                p.tube(neck + h * Y, neck + (h + 0.041) * Y, 0.081, 0x7C9996, 9);
            }
            if i > 0 {
                cable(
                    p,
                    poles[i - 1] + 8.521 * Y + z * Z,
                    neck + 0.2 * Y,
                    0.64,
                    0.016,
                );
            }
        }
        if i == 0 {
            p.block(foot + v(0.137, 1.83, 0.), v(0.173, 0.544, 0.351), ZINC);
            p.block(foot + v(0.227, 1.826, 0.), v(0.036, 0.122, 0.138), 0xE8BE27);
            p.tube(
                foot + X * 0.137 + Y * 1.912,
                foot + X * 0.137 + Y * 6.19,
                0.023,
                BLACK,
                7,
            );
            let riser = cabin_frame().transform_point3(v(-2.218, 2.657, -1.188));
            p.tube(riser, riser + 1.147 * Y, 0.034, IRON, 8);
            cable(
                p,
                foot + 6.186 * Y + X * 0.123,
                riser + 1.126 * Y,
                0.58,
                0.021,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn site_keeps_yard_clear() {
        let m = super::build();
        println!("service yard: {} triangles", m.indices.len() / 3);
        assert!(m
            .vertices
            .iter()
            .all(|v| v.pos.x < -11. && v.pos.is_finite() && v.normal.is_normalized()));
        assert!(m.indices.iter().all(|&i| (i as usize) < m.vertices.len()));
    }
}
