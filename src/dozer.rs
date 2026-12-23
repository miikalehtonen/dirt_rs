//! Low-hood crawler with an outside push frame and a six-way blade.
//! The caller owns the track groups. Everything here is in their body frame.
use crate::{
    machine::fabrication::{part, Part},
    mesh::Mesh,
};
use glam::{vec3 as v, Mat4, Quat, Vec3};
use std::f32::consts::FRAC_PI_2;

pub const WIDTH: f32 = 3.96;
pub const FACE: f32 = 1.37;
pub const EYE: Vec3 = v(-0.68, 2.825, 0.);
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const BOTH: [f32; 2] = [-1., 1.];
const PAINT: u32 = 0xFFAB16;
const OCHRE: u32 = 0xDD870F;
const GRAPHITE: u32 = 0x34383B;
const BLACK: u32 = 0x02191C20;
const GRIP: u32 = 0x022B2B2C;
const BOLT: u32 = 0x0187847D;
const DARK: u32 = 0x05454240;
const SHEET: u32 = 0x0758534C;
const BLADE: u32 = 0x088F887D;
const ROD: u32 = 0x09CFD7DA;
const GLASS: u32 = 0x03446773;
const MIRROR: u32 = 0x0AB1C1C9;
const BRAKE: u32 = 0x0BC7311A;
const AMBER: u32 = 0x0BFF8015;
const MESH: u32 = 0x0C24292B;
const LAMP: u32 = 0x04FFF1CC;

// All anchor locations are shared by the geometry and the kinematic chain.
const CROSS: Vec3 = v(2.411, 0.78, 0.);
const SADDLE: Vec3 = v(-0.63, 0.67, 0.);
const ARM_SPAN: f32 = 1.583;
const TRUNNION: Vec3 = v(-0.035, 0.556, ARM_SPAN);
const LIFT_BASE: Vec3 = v(0.56, 1.676, ARM_SPAN);
const LIFT_END: Vec3 = v(-0.046, 0.197, ARM_SPAN);
const STEER_BASE: Vec3 = v(0.067, 0.113, 1.315);
const STEER_END: Vec3 = v(-0.585, 0.931, 0.692);
const LIFT_TUBE: f32 = 1.364;
const STEER_TUBE: f32 = 0.548;

fn side(a: Vec3, s: f32) -> Vec3 {
    v(a.x, a.y, s * a.z)
}

pub fn blade(lift: f32, tilt: f32, angle: f32) -> Mat4 {
    Mat4::from_translation(v(3.96, lift, 0.))
        * Mat4::from_rotation_y(angle)
        * Mat4::from_rotation_x(tilt)
}

fn along(a: Vec3, b: Vec3, length: f32) -> Mat4 {
    let d = b - a;
    Mat4::from_scale_rotation_translation(
        v(d.length() / length, 1., 1.),
        Quat::from_rotation_arc(X, d.normalize()),
        a,
    )
}
fn actuator(out: &mut Vec<Mat4>, a: Vec3, b: Vec3, barrel: f32) {
    let axis = (b - a).normalize();
    out.push(Mat4::from_rotation_translation(
        Quat::from_rotation_arc(X, axis),
        a,
    ));
    out.push(along(a + axis * barrel, b, 1.));
}
pub fn transforms(lift: f32, tilt: f32, angle: f32) -> Vec<Mat4> {
    let cutting = blade(lift, tilt, angle);
    let cross = CROSS + Y * lift;
    let mut out = Vec::with_capacity(15);
    out.extend([
        Mat4::IDENTITY,
        cutting,
        Mat4::from_translation(cross),
        along(cross, cutting.transform_point3(SADDLE), 1.),
    ]);
    for s in BOTH {
        out.push(along(
            side(TRUNNION, s),
            cross + s * ARM_SPAN * Z,
            CROSS.x - TRUNNION.x,
        ));
    }
    for s in BOTH {
        actuator(
            &mut out,
            side(LIFT_BASE, s),
            cross + side(LIFT_END, s),
            LIFT_TUBE,
        );
    }
    for s in BOTH {
        actuator(
            &mut out,
            cross + side(STEER_BASE, s),
            cutting.transform_point3(side(STEER_END, s)),
            STEER_TUBE,
        );
    }
    out.push(Mat4::IDENTITY);
    out
}
pub fn build() -> Vec<Mesh> {
    let mut parts = Vec::with_capacity(15);
    parts.extend([part(body), moldboard(), part(crossmember), part(push_block)]);
    for s in BOTH {
        parts.push(part(|p| arm(p, s)));
    }
    for (length, radius) in [(LIFT_TUBE, 0.108), (STEER_TUBE, 0.078)] {
        for s in BOTH {
            parts.push(part(|p| cylinder(p, length, radius, s)));
            parts.push(part(|p| p.tube(-X * 0.045, X, radius * 0.575, ROD, 22)));
        }
    }
    parts.push(part(windows));
    parts
}

// Rolled sheet. Concave forward face and boxed top return with replaceable
// lower bits. The entire cutting line lies on the local Z axis.
const BANDS: usize = 24;
fn section(i: usize) -> (f32, f32) {
    let t = i as f32 / BANDS as f32;
    (-0.102 - 1.22 * t * (1. - t) + 0.026 * t, 0.142 + 1.173 * t)
}
fn moldboard() -> Mesh {
    let mut mesh = part(|p| {
        let half = WIDTH * 0.5;
        let edge = half - 0.058;
        for i in 0..BANDS {
            let (x, y) = section(i);
            let (xx, yy) = section(i + 1);
            let color = match i {
                0..=4 => 0x08807769,
                5..=13 => 0x07675F55,
                14..=20 => SHEET,
                _ => OCHRE,
            };
            p.quad(
                v(x, y, -edge),
                v(xx, yy, -edge),
                v(xx, yy, edge),
                v(x, y, edge),
                color,
            );
        }
        let mut profile = Vec::new();
        for i in 0..=BANDS {
            profile.push(section(i));
        }
        for i in (0..=BANDS).rev() {
            let (x, y) = section(i);
            let (xx, yy) = section(i.saturating_sub(1));
            if i > 0 {
                p.quad(
                    v(x - 0.067, y, -edge),
                    v(xx - 0.067, yy, -edge),
                    v(xx - 0.067, yy, edge),
                    v(x - 0.067, y, edge),
                    OCHRE,
                );
            }
            profile.push((x - 0.096, y));
        }
        for s in BOTH {
            p.plate(&profile, (half - 0.032) * s, 0.052, 0., SHEET);
            // Reinforced cheeks and replaceable corner shoes.
            let z = s * (half - 0.026);
            p.plate(
                &[
                    (-0.19, 0.047),
                    (-0.025, 0.034),
                    (-0.21, 0.304),
                    (-0.34, 0.558),
                    (-0.347, 0.885),
                    (-0.17, 1.245),
                    (-0.043, 1.31),
                    (-0.206, 1.329),
                    (-0.53, 0.965),
                    (-0.54, 0.39),
                ],
                z,
                0.052,
                0.005,
                PAINT,
            );
            for (x, y) in [
                (-0.225, 0.199),
                (-0.394, 0.477),
                (-0.424, 0.765),
                (-0.35, 1.056),
                (-0.199, 1.247),
            ] {
                p.disc(v(x, y, z + s * 0.032), 0.025, 0.021, BOLT, 6);
            }
        }
        for (z, w) in [(-1.80, 0.36), (-0.81, 1.614), (0.81, 1.614), (1.80, 0.36)] {
            p.plate(
                &[(0., 0.), (-0.114, 0.205), (-0.22, 0.205), (-0.081, 0.011)],
                z,
                w,
                0.,
                BLADE,
            );
            let holes = if w < 0.5 { 2 } else { 8 };
            for j in 0..holes {
                let center = v(
                    -0.059,
                    0.108,
                    z + w * ((j as f32 + 0.5) / holes as f32 - 0.5),
                );
                let normal = v(0.873, 0.488, 0.);
                p.tube(
                    center - normal * 0.004,
                    center + normal * 0.009,
                    0.024,
                    DARK,
                    10,
                );
                p.tube(
                    center + normal * 0.009,
                    center + normal * 0.017,
                    0.017,
                    BOLT,
                    6,
                );
            }
        }
        p.block(v(-0.123, 1.323, 0.), v(0.115, 0.094, WIDTH - 0.04), PAINT);
        p.block(v(-0.178, 1.369, 0.), v(0.035, 0.025, WIDTH - 0.13), BLADE);
        p.block(v(-0.491, 0.644, 0.), v(0.122, 0.251, 3.8), OCHRE);
        p.block(v(-0.377, 1.109, 0.), v(0.138, 0.106, 3.76), PAINT);
        for z in [
            -1.794, -1.31, -0.746, -0.638, -0.134, 0.134, 0.638, 0.746, 1.31, 1.794,
        ] {
            p.plate(
                &[
                    (-0.183, 0.165),
                    (-0.433, 0.542),
                    (-0.45, 0.819),
                    (-0.296, 1.137),
                    (-0.147, 1.304),
                    (-0.242, 1.304),
                    (-0.58, 0.971),
                    (-0.583, 0.471),
                    (-0.272, 0.165),
                ],
                z,
                0.041,
                0.004,
                PAINT,
            );
        }
        p.disc(SADDLE, 0.163, 0.366, DARK, 18);
        for s in BOTH {
            p.disc(side(STEER_END, s), 0.082, 0.198, GRAPHITE, 14);
            p.disc(side(STEER_END, s) + Z * s * 0.104, 0.046, 0.018, BOLT, 8);
        }
    });
    // Smooth only the rolled material. Keep the cutting edge and welds hard.
    for i in 0..BANDS {
        for (j, k) in [i, i + 1, i + 1, i].into_iter().enumerate() {
            let t = k as f32 / BANDS as f32;
            mesh.vertices[4 * i + j].normal = v(1.173, 1.194 - 2.44 * t, 0.).normalize();
        }
    }
    mesh
}
fn crossmember(p: &mut Part) {
    p.block(Vec3::ZERO, v(0.218, 0.233, 3.206), OCHRE);
    p.block(Y * 0.078, v(0.235, 0.041, 3.27), PAINT);
    for s in BOTH {
        p.disc(Z * s * ARM_SPAN, 0.143, 0.227, OCHRE, 16);
        p.disc(side(LIFT_END, s), 0.096, 0.199, GRAPHITE, 14);
        p.disc(side(LIFT_END, s) + s * 0.105 * Z, 0.053, 0.025, BOLT, 8);
        p.disc(side(STEER_BASE, s), 0.087, 0.152, GRAPHITE, 12);
        p.plate(
            &[
                (-0.113, -0.09),
                (0.11, -0.069),
                (0.038, 0.185),
                (-0.097, 0.218),
            ],
            s * ARM_SPAN,
            0.15,
            0.011,
            PAINT,
        );
    }
}
fn push_block(p: &mut Part) {
    p.plate(
        &[
            (0., -0.115),
            (0.93, -0.147),
            (1., -0.078),
            (1., 0.086),
            (0.941, 0.161),
            (0., 0.151),
        ],
        0.,
        0.219,
        0.02,
        DARK,
    );
    for s in BOTH {
        p.block(v(0.199, 0., s * 0.232), v(0.293, 0.192, 0.24), OCHRE);
        p.disc(v(0.22, 0., s * 0.349), 0.087, 0.034, BOLT, 10);
    }
}
fn arm(p: &mut Part, s: f32) {
    let len = CROSS.x - TRUNNION.x;
    p.plate(
        &[
            (-0.129, -0.082),
            (-0.073, -0.125),
            (len + 0.034, -0.136),
            (len + 0.093, 0.074),
            (len - 0.11, 0.139),
            (0.125, 0.11),
            (-0.067, 0.143),
            (-0.131, 0.074),
        ],
        0.,
        0.174,
        0.014,
        PAINT,
    );
    p.plate(
        &[
            (0.228, -0.063),
            (len - 0.127, -0.079),
            (len - 0.18, 0.038),
            (0.309, 0.059),
        ],
        s * 0.089,
        0.018,
        0.003,
        OCHRE,
    );
    for x in [0., len] {
        p.disc(v(x, 0., s * 0.094), 0.108, 0.051, DARK, 16);
        p.disc(v(x, 0., s * 0.127), 0.044, 0.02, BOLT, 8);
    }
}
fn cylinder(p: &mut Part, len: f32, r: f32, s: f32) {
    p.tube(X * 0.042, X * (len - 0.018), r, PAINT, 24);
    for (t, w, scale, color) in [
        (0.064, 0.035, 1.13, GRAPHITE),
        (len - 0.099, 0.029, 1.09, OCHRE),
        (len - 0.066, 0.04, 1.13, GRAPHITE),
        (len - 0.026, 0.022, 1.02, BOLT),
        (len - 0.004, 0.014, 0.79, BLACK),
    ] {
        p.tube(X * t, X * (t + w), r * scale, color, 18);
    }
    let side = Z * (s * r);
    p.pipe(
        &[
            X * 0.11 + side * 0.87,
            X * 0.11 + side * 1.38,
            X * 0.139 + side * 1.48,
            X * (len - 0.186) + side * 1.48,
            X * (len - 0.152) + side * 1.33,
            X * (len - 0.152) + side * 0.87,
        ],
        r * 0.124,
        BLACK,
        8,
    );
    for x in [0.11, len - 0.152] {
        p.tube(X * x + side * 0.89, X * x + side * 1.22, r * 0.228, BOLT, 6);
    }
}

// Short-overhang engine and boxed fenders leave the operator a sight line
// on both tips of the blade, including at the limits of the angle cylinders.
fn body(p: &mut Part) {
    p.plate(
        &[
            (-2.223, 0.704),
            (-1.983, 0.449),
            (1.524, 0.437),
            (2.064, 0.806),
            (2.058, 1.204),
            (-2.208, 1.232),
        ],
        0.,
        1.515,
        0.062,
        DARK,
    );
    p.deck(v(-0.15, 1.145, 0.), v(4.202, 0.218, 2.251), 0.178, PAINT);
    p.deck(v(-0.675, 1.26, 0.), v(2.559, 0.172, 2.504), 0.114, GRAPHITE);
    for s in BOTH {
        // Footwalks, nonslip strips, lube access and the lift hinge castings.
        p.plate(
            &[
                (-2.19, 1.073),
                (1.38, 1.045),
                (1.75, 1.141),
                (1.532, 1.209),
                (-2.038, 1.331),
            ],
            s * 1.163,
            0.188,
            0.022,
            OCHRE,
        );
        for i in 0..18 {
            p.block(
                v(-1.739 + i as f32 * 0.119, 1.356, s * 1.061),
                v(0.034, 0.02, 0.321),
                GRIP,
            );
        }
        let hub = side(TRUNNION, s);
        p.disc(hub - Z * s * 0.142, 0.144, 0.237, DARK, 18);
        p.plate(
            &[
                (0.123, 1.149),
                (0.974, 1.09),
                (0.847, 1.424),
                (0.676, 1.795),
                (0.413, 1.765),
                (0.248, 1.481),
            ],
            s * 1.27,
            0.464,
            0.03,
            PAINT,
        );
        p.plate(
            &[(0.277, 1.202), (0.823, 1.176), (0.658, 1.529), (0.4, 1.55)],
            s * 1.512,
            0.031,
            0.007,
            OCHRE,
        );
        let hinge = side(LIFT_BASE, s);
        p.disc(hinge, 0.146, 0.324, GRAPHITE, 20);
        p.disc(hinge + Z * (s * 0.16), 0.081, 0.028, BOLT, 14);
        p.disc(hinge + Z * (s * 0.18), 0.038, 0.021, DARK, 6);
        for x in [0.382, 0.683] {
            p.disc(v(x, 1.262, s * 1.539), 0.028, 0.03, BOLT, 6);
        }
        for y in [1.341, 1.415] {
            p.pipe(
                &[
                    v(-0.15, y, 0.72 * s),
                    v(0.165, y, 0.977 * s),
                    v(0.2, y + 0.105, 1.127 * s),
                    v(0.338, y + 0.125, 1.484 * s),
                    v(0.428, 1.626, s * 1.535),
                ],
                0.022,
                BLACK,
                8,
            );
        }
        p.pipe(
            &[
                v(-1.631, 1.303, s * 1.217),
                v(-1.618, 1.879, s * 1.217),
                v(-1.541, 1.971, s * 1.217),
                v(-1.421, 1.971, s * 1.217),
                v(-1.368, 1.905, s * 1.217),
                v(-1.368, 1.319, s * 1.217),
            ],
            0.027,
            GRAPHITE,
            9,
        );
    }
    engine(p);
    cab(p);
    ballast(p);
}
fn engine(p: &mut Part) {
    p.plate(
        &[
            (0.045, 1.17),
            (1.901, 1.138),
            (2.111, 1.329),
            (2.082, 1.74),
            (1.937, 1.88),
            (0.36, 2.048),
            (0.045, 1.989),
        ],
        0.,
        1.392,
        0.047,
        PAINT,
    );
    p.plate(
        &[
            (0.163, 1.975),
            (1.987, 1.79),
            (1.93, 1.922),
            (0.301, 2.091),
            (0.149, 2.046),
        ],
        0.,
        1.265,
        0.023,
        GRAPHITE,
    );
    for s in BOTH {
        let z = s * 0.715;
        p.plate(
            &[
                (0.19, 1.384),
                (1.625, 1.302),
                (1.641, 1.752),
                (0.194, 1.902),
            ],
            z,
            0.042,
            0.009,
            GRAPHITE,
        );
        p.plate(
            &[(0.217, 1.414), (0.94, 1.369), (0.94, 1.798), (0.217, 1.868)],
            z + s * 0.023,
            0.028,
            0.005,
            PAINT,
        );
        p.block(v(0.306, 1.604, z + s * 0.04), v(0.06, 0.129, 0.035), BLACK);
        p.plate(
            &[(0.982, 1.369), (1.601, 1.329), (1.61, 1.72), (0.982, 1.793)],
            z + s * 0.025,
            0.02,
            0.002,
            MESH,
        );
        for i in 0..8 {
            let x = 0.994 + i as f32 * 0.076;
            let y = 1.398 - i as f32 * 0.005;
            p.block(
                v(x + 0.043, y + 0.17, z + s * 0.043),
                v(0.022, 0.333, 0.033),
                GRAPHITE,
            );
        }
        p.plate(
            &[
                (1.724, 1.051),
                (1.957, 1.108),
                (2.107, 1.268),
                (2.113, 1.758),
                (1.956, 1.887),
                (1.78, 1.908),
            ],
            s * 0.704,
            0.144,
            0.019,
            OCHRE,
        );
        for y in [1.208, 1.712] {
            p.disc(v(1.91, y, s * 0.783), 0.033, 0.032, BOLT, 6);
        }
        // Side identification is a painted diagonal and three reflectors.
        p.plate(
            &[
                (0.46, 1.495),
                (0.843, 1.492),
                (0.819, 1.715),
                (0.571, 1.749),
            ],
            s * 0.756,
            0.009,
            0.,
            GRAPHITE,
        );
        for j in 0..3 {
            p.block(
                v(0.603 + 0.072 * j as f32, 1.596, s * 0.763),
                v(0.042, 0.124, 0.005),
                if j == 2 { PAINT } else { 0xD4DBDE },
            );
        }
    }

    // Deep radiator screen behind a steel cage with two centre stays.
    p.group(
        Mat4::from_translation(v(2.104, 1.316, 0.)) * Mat4::from_rotation_y(FRAC_PI_2),
        |p| {
            p.panel(Vec3::ZERO, v(1.417, 1.001, 0.109), 0.099, GRAPHITE);
            p.panel(Z * 0.059, v(1.286, 0.881, 0.031), 0.058, MESH);
            for j in -8..=8 {
                let x = j as f32 * 0.068;
                p.block(v(x, 0., 0.099), v(0.025, 0.849, 0.066), 0x454947);
            }
            for y in [-0.406, -0.229, 0., 0.221, 0.404] {
                p.block(v(0., y, 0.135), v(1.283, 0.026, 0.031), DARK);
            }
            for s in BOTH {
                p.block(v(s * 0.66, 0., 0.099), v(0.057, 0.816, 0.125), PAINT);
                for y in [-0.343, -0.11, 0.11, 0.343] {
                    p.disc(v(s * 0.66, y, 0.17), 0.018, 0.021, BOLT, 6);
                }
            }
            p.panel(v(0., 0.131, 0.144), v(0.485, 0.144, 0.037), 0.029, DARK);
            for i in -1..=1 {
                let x = i as f32 * 0.116;
                p.plate(
                    &[
                        (x - 0.058, 0.094),
                        (x + 0.008, 0.094),
                        (x + 0.065, 0.168),
                        (x - 0.001, 0.168),
                    ],
                    0.167,
                    0.012,
                    0.,
                    PAINT,
                );
            }
        },
    );

    // A perforated heat shield, rain elbow and soot-darkened opening.
    let exhaust = v(0.83, 1.992, 0.562);
    p.tube(exhaust - Y * 0.041, exhaust + Y * 0.514, 0.121, MESH, 20);
    for j in 0..9 {
        let c = exhaust + Y * (j as f32 * 0.053 + 0.038);
        p.tube(c, c + 0.014 * Y, 0.126, DARK, 20);
    }
    let lip = exhaust + v(-0.16, 0.981, 0.);
    p.pipe(
        &[
            exhaust + 0.47 * Y,
            exhaust + 0.791 * Y,
            exhaust + v(-0.018, 0.867, 0.),
            exhaust + v(-0.073, 0.921, 0.),
            lip,
        ],
        0.081,
        GRAPHITE,
        18,
    );
    let tangent = v(-0.823, 0.568, 0.);
    p.tube(lip - tangent * 0.017, lip, 0.088, BOLT, 20);
    p.tube(lip, lip + tangent * 0.003, 0.078, BLACK, 20);
    let intake = v(1.103, 1.956, -0.414);
    p.tube(intake - Y * 0.025, intake + Y * 0.243, 0.076, BLACK, 18);
    p.tube(intake + Y * 0.182, intake + Y * 0.299, 0.12, MESH, 18);
    p.tube(intake + Y * 0.289, intake + Y * 0.329, 0.137, GRAPHITE, 20);
    p.tube(intake + Y * 0.328, intake + Y * 0.353, 0.113, GRIP, 18);
}
fn ballast(p: &mut Part) {
    p.deck(v(-2.016, 1.423, 0.), v(0.765, 0.825, 2.196), 0.181, PAINT);
    p.deck(
        v(-2.038, 1.838, 0.),
        v(0.781, 0.102, 2.175),
        0.157,
        GRAPHITE,
    );
    p.deck(v(-2.096, 1.004, 0.), v(0.752, 0.223, 2.067), 0.085, DARK);
    for s in BOTH {
        p.block(v(-2.048, 1.414, s * 1.106), v(0.355, 0.36, 0.059), GRAPHITE);
        for i in 0..4 {
            p.block(
                v(-2.039, 1.302 + i as f32 * 0.078, s * 1.144),
                v(0.301, 0.024, 0.048),
                BOLT,
            );
        }
        p.block(v(-2.405, 1.571, s * 0.795), v(0.061, 0.167, 0.313), BLACK);
        p.block(v(-2.442, 1.575, s * 0.738), v(0.025, 0.106, 0.159), BRAKE);
        p.block(v(-2.442, 1.575, s * 0.88), v(0.024, 0.106, 0.091), AMBER);
        p.plate(
            &[
                (-2.714, 0.846),
                (-2.295, 0.827),
                (-2.27, 1.188),
                (-2.459, 1.166),
                (-2.726, 0.992),
            ],
            s * 0.126,
            0.083,
            0.012,
            DARK,
        );
    }
    p.disc(v(-2.597, 0.949, 0.), 0.065, 0.438, BOLT, 12);
    p.block(v(-2.408, 1.475, 0.), v(0.031, 0.341, 1.12), MESH);
    for j in -2..=2 {
        p.block(
            v(-2.438, 1.476 + 0.065 * j as f32, 0.),
            v(0.044, 0.031, 1.143),
            GRAPHITE,
        );
    }
    let cap = v(-2.126, 1.894, -0.646);
    p.tube(cap, cap + Y * 0.049, 0.081, BLACK, 14);
    p.tube(cap + Y * 0.042, cap + Y * 0.078, 0.093, OCHRE, 10);
}

fn windows(p: &mut Part) {
    let bottom = 1.863;
    let top = 3.186;
    let r = 0.754;
    p.quad(
        v(0.041, bottom, r),
        v(0.041, bottom, -r),
        v(0.214, top, -r),
        v(0.214, top, r),
        GLASS,
    );
    p.quad(
        v(-1.627, bottom, -r),
        v(-1.627, bottom, r),
        v(-1.54, top, r),
        v(-1.54, top, -r),
        GLASS,
    );
    for s in BOTH {
        let z = 0.769 * s;
        let a = v(-1.626, bottom, z);
        let b = v(0.044, bottom, z);
        let c = v(0.213, top, z);
        let d = v(-1.544, top, z);
        if s > 0. {
            p.quad(a, b, c, d, GLASS);
        } else {
            p.quad(b, a, d, c, GLASS);
        }
    }
}
fn cab(p: &mut Part) {
    p.deck(v(-0.787, 1.428, 0.), v(1.948, 0.199, 1.756), 0.081, BLACK);
    p.deck(v(-0.758, 1.571, 0.), v(1.83, 0.225, 1.679), 0.084, GRAPHITE);
    p.block(v(-1.58, 1.761, 0.), v(0.156, 0.297, 1.521), GRAPHITE);
    p.block(v(-0.017, 1.748, 0.), v(0.183, 0.323, 1.586), GRAPHITE);
    p.block(v(0.041, 1.886, 0.), v(0.104, 0.071, 1.584), BLACK);
    p.deck(
        v(-0.693, 3.175, 0.),
        v(2.031, 0.134, 1.789),
        0.104,
        GRAPHITE,
    );
    p.deck(v(-0.71, 3.263, 0.), v(2.171, 0.142, 1.974), 0.132, PAINT);
    p.deck(v(-0.74, 3.34, 0.), v(1.861, 0.033, 1.777), 0.082, OCHRE);
    p.deck(v(-0.709, 3.372, 0.), v(1.35, 0.072, 1.271), 0.108, GRAPHITE);
    for j in -5..=5 {
        p.block(
            v(-0.73, 3.417, j as f32 * 0.093),
            v(1.146, 0.027, 0.039),
            0x47494C,
        );
    }
    for s in BOTH {
        let z = 0.773 * s;
        p.plate(
            &[
                (-1.71, 1.546),
                (-1.571, 1.544),
                (-1.483, 3.162),
                (-1.614, 3.184),
            ],
            z,
            0.146,
            0.013,
            GRAPHITE,
        );
        p.plate(
            &[
                (-0.04, 1.822),
                (0.109, 1.825),
                (0.279, 3.147),
                (0.152, 3.152),
            ],
            z,
            0.153,
            0.012,
            GRAPHITE,
        );
        p.plate(
            &[
                (-1.584, 1.513),
                (0.088, 1.512),
                (0.094, 1.888),
                (-1.608, 1.914),
            ],
            z,
            0.155,
            0.015,
            GRAPHITE,
        );
        p.block(v(-1.182, 2.52, z), v(0.063, 1.372, 0.091), BLACK);
        p.block(v(-0.655, 2.095, z), v(1.426, 0.051, 0.066), GRAPHITE);
        p.panel(
            v(-0.646, 1.736, s * 0.864),
            v(1.024, 0.243, 0.066),
            0.034,
            PAINT,
        );
        p.block(v(-0.983, 1.743, s * 0.896), v(0.184, 0.086, 0.041), BLACK);
        p.block(v(-0.978, 1.763, s * 0.921), v(0.143, 0.026, 0.018), BOLT);
        // Rolled-over external guard hoop, with sunk plates at both feet.
        p.plate(
            &[
                (-1.747, 1.357),
                (-1.516, 1.36),
                (-1.422, 3.251),
                (-1.625, 3.295),
            ],
            s * 0.941,
            0.172,
            0.023,
            GRAPHITE,
        );
        p.block(v(-1.646, 1.375, s * 0.935), v(0.386, 0.09, 0.263), DARK);
        p.pipe(
            &[
                v(-1.095, 1.694, s * 0.846),
                v(-1.122, 1.734, s * 0.979),
                v(-1.114, 1.845, s * 1.014),
                v(-1.113, 2.475, s * 1.014),
                v(-1.119, 2.553, s * 0.973),
                v(-1.17, 2.585, s * 0.803),
            ],
            0.019,
            PAINT,
            9,
        );
        for front in [false, true] {
            let dir = if front { 1. } else { -1. };
            let lamp = v(if front { 0.337 } else { -1.789 }, 3.136, s * 0.675);
            p.block(lamp, v(0.174, 0.196, 0.32), BLACK);
            p.block(lamp + dir * 0.091 * X, v(0.022, 0.149, 0.266), BOLT);
            for j in 0..4 {
                p.block(
                    lamp + dir * 0.106 * X + (j as f32 - 1.5) * 0.064 * Z,
                    v(0.021, 0.119, 0.049),
                    LAMP,
                );
            }
        }
        let mirror = v(0.072, 2.747, s * 1.133);
        p.pipe(
            &[
                v(0.122, 3.104, z),
                v(0.083, 3.066, s * 1.106),
                v(0.073, 3.032, s * 1.134),
                mirror,
            ],
            0.017,
            DARK,
            8,
        );
        p.group(
            Mat4::from_translation(mirror) * Mat4::from_rotation_y(FRAC_PI_2 - s * 0.28),
            |p| {
                p.panel(Vec3::ZERO, v(0.189, 0.326, 0.068), 0.038, BLACK);
                p.panel(-Z * 0.036, v(0.156, 0.29, 0.012), 0.028, MIRROR);
            },
        );
    }
    let mast = v(-1.42, 3.323, 0.612);
    for (lo, hi, r, c) in [
        (0., 0.051, 0.096, BLACK),
        (0.051, 0.146, 0.075, AMBER),
        (0.146, 0.166, 0.065, AMBER),
    ] {
        p.tube(mast + Y * lo, mast + Y * hi, r, c, 16);
    }
    p.tube(
        v(-1.499, 3.315, -0.703),
        v(-1.59, 3.933, -0.705),
        0.006,
        BLACK,
        6,
    );
    // Windscreen sweep is parked below and beside the operator sight line.
    p.tube(
        v(0.072, 1.911, -0.391),
        v(0.14, 2.304, -0.666),
        0.013,
        BLACK,
        7,
    );
    p.tube(
        v(0.084, 1.956, -0.661),
        v(0.204, 2.88, -0.661),
        0.012,
        BLACK,
        7,
    );
    cockpit(p);
}
fn cockpit(p: &mut Part) {
    let x = EYE.x - 0.09;
    p.block(v(x, 1.811, 0.), v(0.48, 0.294, 0.477), BLACK);
    for i in 0..4 {
        p.deck(
            v(x, 1.739 + i as f32 * 0.055, 0.),
            v(0.541, 0.035, 0.488),
            0.042,
            GRIP,
        );
    }
    p.deck(v(x, 1.993, 0.), v(0.628, 0.155, 0.591), 0.07, 0x02464A4C);
    p.group(
        Mat4::from_translation(v(x - 0.334, 2.279, 0.)) * Mat4::from_rotation_z(0.122),
        |p| {
            p.deck(Vec3::ZERO, v(0.146, 0.768, 0.552), 0.049, GRIP);
            p.deck(
                v(-0.023, 0.501, 0.),
                v(0.142, 0.189, 0.387),
                0.046,
                0x023F474C,
            );
        },
    );
    for s in BOTH {
        let handle = v(x + 0.227, 2.18, s * 0.397);
        p.deck(
            v(x, 2.103, s * 0.397),
            v(0.657, 0.151, 0.145),
            0.048,
            GRAPHITE,
        );
        p.deck(
            v(x - 0.108, 2.194, s * 0.397),
            v(0.347, 0.053, 0.129),
            0.035,
            GRIP,
        );
        p.tube(handle - Y * 0.025, handle + Y * 0.048, 0.064, BLACK, 12);
        p.tube(handle, handle + v(0.045, 0.153, 0.), 0.022, BOLT, 10);
        let cap = handle + v(0.046, 0.169, 0.);
        p.tube(cap - Y * 0.061, cap + Y * 0.069, 0.04, GRIP, 12);
        p.tube(
            cap + Y * 0.069,
            cap + Y * 0.076,
            0.023,
            if s < 0. { AMBER } else { BRAKE },
            9,
        );
        p.block(v(-0.27, 1.754, s * 0.204), v(0.172, 0.074, 0.16), BLACK);
    }
    p.block(v(-0.094, 1.91, 0.), v(0.244, 0.156, 1.112), GRIP);
    p.group(
        Mat4::from_translation(v(-0.143, 2.115, 0.429)) * Mat4::from_rotation_y(FRAC_PI_2 - 0.327),
        |p| {
            p.panel(Vec3::ZERO, v(0.258, 0.343, 0.059), 0.041, BLACK);
            p.block(v(0., 0.021, -0.034), v(0.213, 0.246, 0.012), 0x26373C);
            for i in -2..=2 {
                p.disc(v(0.041 * i as f32, -0.13, -0.034), 0.012, 0.012, GRIP, 8);
            }
        },
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn blade_edges_and_pins_follow_the_hydraulics() {
        let model = build();
        let triangles: usize = model.iter().map(|m| m.indices.len() / 3).sum();
        println!(
            "Dozer upper groups: {}, triangles: {triangles}",
            model.len()
        );
        assert!(triangles <= 40_000);
        assert!(model
            .last()
            .unwrap()
            .vertices
            .iter()
            .all(|v| v.material == 3.));
        for (i, m) in model.iter().enumerate() {
            assert!(!m.indices.is_empty() && m.vertices.len() < 65536);
            assert!(m
                .vertices
                .iter()
                .all(|v| v.pos.is_finite() && v.normal.is_normalized()));
            for &[a, b, c] in m.indices.as_chunks::<3>().0 {
                let [a, b, c] = [a, b, c].map(|j| m.vertices[j as usize].pos);
                assert!(
                    (b - a).cross(c - a).length_squared() > 1e-16,
                    "degenerate {i}: {a:?} {b:?} {c:?}"
                );
            }
        }
        let close = |a: Vec3, b: Vec3| assert!(a.distance(b) < 0.00001, "{a:?} {b:?}");
        for h in [-0.5, 0., 1.45] {
            for t in [-0.24, 0., 0.24] {
                for a in [-0.5, 0., 0.5] {
                    let frames = transforms(h, t, a);
                    assert_eq!(frames.len(), model.len());
                    assert!(frames.iter().all(|m| m.is_finite() && m.determinant() > 0.));
                    let lip = blade(h, t, a);
                    close(lip.transform_point3(Vec3::ZERO), v(3.96, h, 0.));
                    close(frames[3].transform_point3(X), lip.transform_point3(SADDLE));
                    for (i, s) in BOTH.into_iter().enumerate() {
                        let end = Z * (s * WIDTH * 0.5);
                        assert!(model[1].vertices.iter().any(|q| q.pos.distance(end) < 1e-5));
                        close(frames[1].transform_point3(end), lip.transform_point3(end));
                        let cross = CROSS + h * Y;
                        close(
                            frames[4 + i].transform_point3(X * (CROSS.x - TRUNNION.x)),
                            cross + Z * (s * ARM_SPAN),
                        );
                        close(
                            frames[7 + i * 2].transform_point3(X),
                            cross + side(LIFT_END, s),
                        );
                        close(
                            frames[11 + i * 2].transform_point3(X),
                            lip.transform_point3(side(STEER_END, s)),
                        );
                    }
                }
            }
        }
    }
}
