use crate::{
    compute::Soil,
    machine::{AXLE, TRACK_Z},
    mesh::{Mesh, Vertex},
};
use glam::{Vec2, Vec3};
#[path = "clods.rs"]
mod clods;
#[path = "regions.rs"]
mod regions;
use regions::{Column, Stream};

pub const N: usize = 321;
pub const STEP: f32 = 0.125;
pub const HALF: f32 = 20.;
pub const VOLUME: f32 = STEP * STEP;
pub fn smooth(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}
pub fn hash(i: i32, j: i32) -> f32 {
    let mut x = (i as u32).wrapping_mul(0x9e3779b1) ^ (j as u32).wrapping_mul(0x85ebca77);
    x = (x ^ (x >> 16)).wrapping_mul(0x7feb352d);
    x = (x ^ (x >> 15)).wrapping_mul(0x846ca68b);
    (x ^ (x >> 16)) as f32 / 4294967296.
}
pub fn noise(x: f32, z: f32) -> f32 {
    let (a, b) = (x.floor() as i32, z.floor() as i32);
    let s = smooth(0., 1., x - a as f32);
    let t = smooth(0., 1., z - b as f32);
    let row = |b| hash(a, b) * (1. - s) + hash(a + 1, b) * s;
    row(b) * (1. - t) + row(b + 1) * t
}
// Gravel service road through the valley, with periodic branches into new terrain.
fn road(x: f32, z: f32) -> f32 {
    let main = (z + 4.0 + (x * 0.039).sin() * 4.1 + (x * 0.014).sin() * 9.).abs();
    let side = ((x + 57. + (z * 0.036).sin() * 6.).rem_euclid(158.) - 79.).abs();
    main.min(side)
}
fn rim(x: f32, z: f32) -> f32 {
    let a = (x + 17.).rem_euclid(115.) - 53.;
    let b = (z + 77.).rem_euclid(133.) - 52.;
    (a * a * 0.55 + b * b).sqrt() + noise(x * 0.12, z * 0.12) * 2.
}
pub fn green(x: f32, z: f32) -> f32 {
    let patch = noise(x * 0.14 + 7., z * 0.14);
    let yard = Vec2::new((x + 1.) * 0.74, z).length() + patch * 4.;
    smooth(7.5, 13.8, yard)
        * smooth(2.45, 5.25, road(x, z) + patch - 0.65)
        * smooth(11., 20., rim(x, z))
        * (0.78 + 0.22 * patch)
}
pub fn base(x: f32, z: f32) -> f32 {
    profile(x, z).0
}
// Keep two datums: the original map includes the yard stockpiles,
// while density, bedrock and sliding depend on the surface below them.
fn profile(x: f32, z: f32) -> (f32, f32) {
    let distance = Vec2::new(x, z).length();
    let d = road(x, z);
    let soil = smooth(2.6, 7.6, d);
    let low = (noise(x * 0.009 + 0.54, z * 0.009 + 0.17) - 0.42) * 16.
        + (noise(x * 0.022 + 33., z * 0.022) - 0.4) * 3.2;
    let meadow =
        (noise(x * 0.043, z * 0.043) - 0.45) * 2.1 + (noise(x * 0.16, z * 0.16) - 0.5) * 0.46;
    let ledge = smooth(19., 7., rim(x, z));
    let outcrop =
        ledge * (4.4 + 3.1 * noise(x * 0.12, z * 0.12) + 0.62 * noise(x * 0.55, z * 0.55));
    let rough = (noise(x * 0.95, z * 0.95) - 0.5) * 0.58 + (noise(x * 2.7, z * 2.7) - 0.5) * 0.19;
    let path = (noise(x * 0.19, z * 0.19) - 0.5) * 0.13 + rough * 0.105;
    let mound = |cx, cz, sx, sz| {
        let v = Vec2::new((x - cx) / sx, (z - cz) / sz);
        (1. - v.length()).max(0.)
    };
    let native = path
        + smooth(11., 42., distance) * low
        + soil * (meadow * smooth(10., 26., distance) + outcrop);
    let initial = native
        + (1.16 + rough * 0.5) * mound(7.35, 0., 2.55, 2.38)
        + (1.65 + rough) * mound(12., 9., 4.8, 3.8)
        + (1.02 + rough * 0.55) * mound(4., 8., 3.1, 3.4);
    (initial, native)
}

pub(crate) fn coord(i: usize) -> f32 {
    i as f32 * STEP - HALF
}
fn sample_idx(x: f32) -> usize {
    ((x + HALF) / STEP).round().clamp(0., (N - 1) as f32) as usize
}
#[derive(Clone, Copy)]
pub(crate) struct TreadMotion {
    pub ground_speed: f32,
    pub belt_speed: f32,
    pub turn_speed: f32,
    pub yaw_rate: f32,
    pub dt: f32,
    pub dozer: bool,
}
#[derive(Clone)]
pub struct Terrain {
    /// World-space centre of the fixed-size mesh and simulation buffers.
    pub origin: Vec2,
    stream: Stream,
    original_bed: Vec<f32>,
    pub cells: Vec<[f32; 2]>, // [surface, bedrock], metres
    pub original: Vec<f32>,
    pub(crate) native_surface: Vec<f32>,
    pub prints: Vec<f32>,  // relative compaction in [0,1]
    strength: Vec<f32>,    // immutable material profile
    ground: Vec<[f32; 2]>, // OpenCL input scratch, refreshed after a load
    pub mesh: Mesh,
    pub dirty: bool,
    pub fallen: std::collections::BTreeMap<[i32; 2], crate::forest::Fall>,
    pub remaining: u32,
}
// Stable seams across the site. The values tune gameplay, not measured
// geotechnical constants. Freshly placed soil loses native cohesion.
fn substrate(x: f32, z: f32) -> f32 {
    let seam = noise(x * 0.143 + 3.1, z * 0.143 - 1.6);
    let gravel = smooth(0.24, 0.47, seam);
    let clay = smooth(0.55, 0.78, seam);
    0.09 + 0.29 * gravel + 0.37 * clay
}
fn strength_at(surface: f32, original: f32, native: f32, compaction: f32) -> f32 {
    let loose = smooth(0.0, 0.13, surface - original);
    (native + (0.105 - native) * loose + 0.45 * compaction).min(0.97)
}
fn indices(m: &mut Mesh, width: usize, rows: usize) {
    for z in 0..rows - 1 {
        for x in 0..width - 1 {
            let i = (x + z * width) as u32;
            let j = i + width as u32;
            m.indices.extend_from_slice(&[i, j, i + 1, i + 1, j, j + 1]);
        }
    }
}
fn rock_fraction(x: f32, z: f32) -> f32 {
    smooth(17., 10., rim(x, z)) * smooth(3.2, 6.6, road(x, z))
}
// Both newly streamed cells and off-window queries use this generator.
fn generated(x: f32, z: f32) -> Column {
    let (h, native) = profile(x, z);
    let stone = rock_fraction(x, z);
    let depth = 1.5 + 1.6 * noise(x * 0.16, z * 0.16);
    let bed = native - depth * (1. - stone) - 0.045 * stone;
    Column {
        height: h,
        native,
        bed,
        strength: substrate(x, z),
    }
}
impl Terrain {
    pub fn new() -> Self {
        let mut mesh = Mesh::default();
        let mut cells = Vec::with_capacity(N * N);
        let mut strength = Vec::with_capacity(N * N);
        let mut native_surface = Vec::with_capacity(N * N);
        for j in 0..N {
            for i in 0..N {
                let (x, z) = (coord(i), coord(j));
                let c = generated(x, z);
                cells.push([c.height, c.bed]);
                strength.push(c.strength);
                native_surface.push(c.native);
                mesh.vertices.push(Vertex {
                    pos: Vec3::new(x, c.height, z),
                    normal: Vec3::Y,
                    color: Vec3::new(green(x, z), rock_fraction(x, z), 0.),
                    material: 5.25,
                });
            }
        }
        indices(&mut mesh, N, N);
        clods::seed(&mut mesh);
        let original = cells.iter().map(|c| c[0]).collect();
        Self {
            origin: Vec2::ZERO,
            stream: Stream::new(),
            original_bed: cells.iter().map(|c| c[1]).collect(),
            mesh,
            cells,
            original,
            native_surface,
            prints: vec![0.; N * N],
            strength,
            ground: vec![[0.; 2]; N * N],
            remaining: 0,
            dirty: true,
            fallen: std::collections::BTreeMap::new(),
        }
    }
    pub fn height(&self, p: Vec2) -> f32 {
        let local = p - self.origin;
        if local.abs().max_element() >= HALF {
            return self.world_height(p);
        }
        let s = (local + Vec2::splat(HALF)) / STEP;
        let x = (s.x as usize).min(N - 2);
        let z = (s.y as usize).min(N - 2);
        let k = x + z * N;
        let (u, v) = (s.x - x as f32, s.y - z as f32);
        let h = |i: usize| self.cells[i][0];
        if u + v <= 1. {
            h(k) * (1. - u - v) + h(k + 1) * u + h(k + N) * v
        } else {
            h(k + N + 1) * (u + v - 1.) + h(k + 1) * (1. - v) + h(k + N) * (1. - u)
        }
    }
    // Blade samples stay within reach of the driven crawler.
    pub(crate) fn bedrock_near(&self, p: Vec2) -> f32 {
        let v = p - self.origin;
        debug_assert!(v.abs().max_element() < HALF);
        self.cells[sample_idx(v.x) + N * sample_idx(v.y)][1]
    }
    pub fn resistance(&self, p: Vec2) -> f32 {
        let local = p - self.origin;
        if local.abs().max_element() > HALF {
            return self.world_resistance(p);
        }
        let k = sample_idx(local.x) + sample_idx(local.y) * N;
        let [h, bed] = self.cells[k];
        let soil = strength_at(h, self.native_surface[k], self.strength[k], self.prints[k]);
        1. - (1. - soil) * smooth(0., 0.19, h - bed)
    }
    pub(crate) fn brush(&self, p: Vec2, r: f32) -> impl Iterator<Item = (usize, Vec2)> {
        let p = p - self.origin;
        let a = sample_idx(p.x - r).max(3);
        let b = sample_idx(p.x + r).min(N - 4);
        (sample_idx(p.y - r).max(3)..=sample_idx(p.y + r).min(N - 4))
            .flat_map(move |z| (a..=b).map(move |x| (z * N + x, Vec2::new(coord(x), coord(z)) - p)))
    }
    pub fn deposit(&mut self, p: Vec2, volume: f32, radius: f32) {
        // A parcel launched near an edge may land outside the current
        // simulation window after travel or a teleport.
        if (p - self.origin).abs().max_element() + radius > HALF - 3. * STEP {
            self.deposit_across_edge(p, volume, radius);
            return;
        }
        let weights = || {
            self.brush(p, radius).filter_map(|(k, v)| {
                let w = 1. - v.length() / radius;
                (w > 0.).then_some((k, w))
            })
        };
        let sum = weights().map(|x| x.1).sum::<f32>();
        assert!(sum > 0.);
        for (k, v) in self.brush(p, radius) {
            let w = 1. - v.length() / radius;
            if w <= 0. {
                continue;
            }
            self.cells[k][0] += volume * w / (sum * VOLUME);
            self.prints[k] = 0.;
        }
        self.dirty = true;
        self.remaining = self.remaining.max(40);
    }
    pub(crate) fn fracture(&mut self, p: Vec2) -> f32 {
        let mut amount = 0.;
        let key = (self.origin / STEP).as_ivec2();
        let seed = key.x.wrapping_add(key.y.wrapping_mul(N as i32));
        for (k, v) in self.brush(p, 2.55) {
            let f = (1. - v.length_squared() / 5.7).max(0.);
            let dh = f * f * (1.55 + 0.85 * hash(seed.wrapping_add(k as i32), 11));
            if dh <= 0. {
                continue;
            }
            let cell = &mut self.cells[k];
            cell[0] -= dh;
            cell[1] = cell[1].min(cell[0] - 0.18 * f);
            amount += dh * VOLUME;
            self.prints[k] = 0.;
        }
        self.dirty = true;
        self.remaining = 96;
        amount
    }
    // Split lateral displacement over a footprint instead of rounding a
    // whole column onto one grid point. A passing shoe does not loosen its
    // neighbour: only excavation or a real deposit exposes untracked soil.
    fn track_shoulder(&mut self, local: Vec2, rise: f32) {
        let grid =
            ((local + Vec2::splat(HALF)) / STEP).clamp(Vec2::ONE, Vec2::splat((N - 3) as f32));
        let k = grid.x as usize + grid.y as usize * N;
        let f = grid.fract();
        let east = rise * f.x;
        let west = rise - east;
        self.cells[k][0] += west * (1. - f.y);
        self.cells[k + 1][0] += east * (1. - f.y);
        self.cells[k + N][0] += west * f.y;
        self.cells[k + N + 1][0] += east * f.y;
    }

    // Bearing at the running surface. A rut may be compacted yet have
    // little purchase if the surrounding material is yielding. A trench
    // limits traction even on a packed floor.
    pub fn bearing(&self, p: Vec2) -> f32 {
        let local = p - self.origin;
        let soil = self.resistance(p);
        if local.abs().max_element() >= HALF {
            return soil;
        }
        let k = sample_idx(local.x) + sample_idx(local.y) * N;
        let h = self.cells[k][0];
        let rut = (self.native_surface[k] - h).max(0.);
        let soft = smooth(0.65, 0.1, self.strength[k]);
        (soil - 0.35 * soft * self.prints[k] * smooth(0.035, 0.18, rut)).clamp(0., 1.)
    }

    // One straight, no-slip shoe pass at the nominal sample spacing.
    #[cfg(test)]
    pub(crate) fn tracks(&mut self, p: Vec2, d: Vec2, travel: f32) {
        self.crawl(
            p,
            d,
            travel,
            TreadMotion {
                ground_speed: 1.5,
                belt_speed: 1.5,
                turn_speed: 0.,
                yaw_rate: 0.,
                dt: 0.07,
                dozer: true,
            },
        );
    }

    pub(crate) fn crawl(&mut self, p: Vec2, d: Vec2, travel: f32, m: TreadMotion) {
        if m.dt <= 0.
            || m.belt_speed.abs() + m.turn_speed.abs() + m.ground_speed.abs() + m.yaw_rate.abs()
                < 0.0001
        {
            return;
        }
        let across = d.perp();
        let pitch = 2. * AXLE / 17.;
        let mut moved = false;
        for side in [-1., 1.] {
            let center = p + across * (TRACK_Z * side);
            let belt = m.belt_speed + side * TRACK_Z * m.turn_speed;
            let speed = m.ground_speed + side * TRACK_Z * m.yaw_rate;
            let slip = belt - speed;
            // Fit the supporting plane over both halves of the rail. The
            // ends alone sit high once the middle starts to dig a rut.
            let (mut front, mut back) = (0., 0.);
            for j in 0..6 {
                let v = d * ((j as f32 + 0.5) * AXLE / 6.);
                front += self.height(center + v);
                back += self.height(center - v);
            }
            let level = (front + back) / 12.;
            let slope = (front - back) / (6. * AXLE);
            // The rails and pad width are shared, so the load per area
            // scales with the operating mass of the selected machine.
            let weight = if m.dozer { 1. } else { 23. / 20. };
            // Normal pressure works over contact time, shear over metres
            // slipped. Slower passes therefore pack more of the same soil.
            let pressure_time = m.dt * (0.92 + 0.11 * speed.abs()) * weight;
            for (k, v) in self.brush(center, AXLE + STEP) {
                let t = v.dot(d);
                let lateral = v.dot(across);
                if t.abs() > AXLE || lateral.abs() >= 0.319 {
                    continue;
                }
                let [h, bed] = self.cells[k];
                let support = level + t * slope;
                let contact = smooth(0.125, 0.018, support - h);
                let phase = (t + travel) / pitch * std::f32::consts::TAU;
                let shoe = (0.94 + 0.06 * phase.cos()) * smooth(AXLE, AXLE - 0.32, t.abs());
                let load =
                    contact * shoe * smooth(0.319, 0.20, lateral.abs()) * smooth(0., 0.12, h - bed);
                if load < 0.0001 {
                    continue;
                }
                let packed = self.prints[k];
                let change = (1. - packed) * (1. - (-pressure_time * load).exp());
                let native = self.native_surface[k];
                let loose = smooth(0.01, 0.15, h - native);
                let soft = smooth(0.20, 0.095, self.strength[k]).max(loose);
                let yield_depth = 0.026 - 0.019 * self.strength[k] + 0.060 * soft + 0.025 * loose;
                let pack = change * yield_depth;
                // Turning scrubs the toe and heel sideways even with the
                // correct differential belt speeds. Positive drive sheds
                // the torn material towards the rear, reverse towards the toe.
                let skid = m.yaw_rate * t;
                let sweep = (slip.abs() - 0.012).max(0.) + skid.abs() * 0.52;
                let friable = (1. - self.strength[k]).max(loose);
                let limit = 0.025 + 0.24 * friable.powi(2) + 0.095 * soft;
                // The hull can bottom on the strip between the tracks.
                // A previously excavated floor can still rut, even metres
                // below the map's original surface. Ignore isolated rocks
                // under the hull when estimating its support.
                let datum = if native > h + 0.02 {
                    let mid = p + d * t;
                    let saddle = self
                        .height(mid)
                        .min(self.height(mid + across * (0.25 * side)));
                    native.min(saddle)
                } else {
                    native
                };
                let remaining = (1. - (datum - h).max(0.) / limit).max(0.);
                let shear = sweep
                    * m.dt
                    * load
                    * (0.008 + 0.085 * friable.powi(2) + 0.033 * soft)
                    * (1. - 0.46 * packed)
                    * remaining;
                let lowered = bed.max(h - (pack + shear).min((h - datum + limit).max(0.)));
                let depth = h - lowered;
                if depth <= 0. {
                    continue;
                }
                self.cells[k][0] = lowered;
                self.prints[k] = (packed + change).min(1.);

                // Conserve displaced volume. Split normal squeeze across
                // both edges and bias shear in the direction the pad drags.
                let drag = shear / (pack + shear);
                let axis = center - self.origin + d * (t - 0.39 * drag * slip.clamp(-1., 1.));
                let right = smooth(-STEP, STEP, lateral + 0.16 * drag * skid.clamp(-1., 1.));
                for (sign, share) in [(-1., 1. - right), (1., right)] {
                    if share > 0. {
                        let offset = 0.5 + 0.8 * lateral.abs();
                        for edge in [offset, offset + 0.175] {
                            self.track_shoulder(axis + across * (sign * edge), depth * share * 0.5);
                        }
                    }
                }
                moved = true;
            }
        }
        if moved {
            self.remaining = self.remaining.max(8);
            self.dirty = true;
        }
    }
    fn settle(&mut self, soil: &mut Soil, iterations: usize) {
        for (k, out) in self.ground.iter_mut().enumerate() {
            let h = self.cells[k][0];
            let native = self.native_surface[k];
            // Leave an undisturbed stockpile at its authored rest profile.
            // Only a change of support or disturbance mobilises that bank.
            // A distant track or blade update cannot wake it by itself.
            let datum = if h == self.original[k] { h } else { native };
            *out = [
                datum,
                strength_at(h, native, self.strength[k], self.prints[k]),
            ];
        }
        soil.relax(&mut self.cells, &self.ground, iterations);
    }
    pub fn step(&mut self, soil: &mut Soil, blade: glam::Mat4) {
        use glam::Vec4Swizzles;
        let p = blade.w_axis.xz() - self.origin;
        let barrier = if p.abs().max_element() < HALF + 0.5 * crate::dozer::WIDTH {
            let axis = blade.z_axis.xz();
            let span = axis.length();
            [
                p.x,
                p.y,
                blade.w_axis.y,
                crate::dozer::FACE * blade.y_axis.y,
                axis.x / span,
                axis.y / span,
                blade.z_axis.y / span,
                0.5 * crate::dozer::WIDTH * span,
            ]
        } else {
            [0.; 8]
        };
        if soil.set_blade(barrier) {
            self.remaining = self.remaining.max(24);
        }
        if self.remaining > 0 {
            self.settle(soil, 4);
            self.remaining -= 1;
            self.dirty = true;
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn volume(t: &Terrain) -> f64 {
        t.cells.iter().map(|v| v[0] as f64).sum::<f64>() * VOLUME as f64
    }
    #[test]
    fn material_balance() {
        let mut t = Terrain::new();
        let before = volume(&t);
        let m = t.fracture(Vec2::new(14., 0.));
        assert!(m > 6.);
        t.deposit(Vec2::new(-1., 4.), m, 2.4);
        assert!((volume(&t) - before).abs() < 0.0001);
        assert!(t.cells.iter().all(|v| v[0] >= v[1]));
    }
    #[test]
    fn tracks_still_dig_on_a_deep_cut_floor() {
        let mut t = Terrain::new();
        t.native_surface.fill(0.);
        t.strength.fill(0.1);
        t.cells.fill([-1.2, -1.7]);
        for _ in 0..24 {
            t.crawl(
                Vec2::ZERO,
                Vec2::X,
                0.,
                TreadMotion {
                    ground_speed: 0.,
                    belt_speed: 1.,
                    turn_speed: 0.,
                    yaw_rate: 0.,
                    dt: 1. / 60.,
                    dozer: true,
                },
            );
        }
        assert!(t.height(Vec2::Y * TRACK_Z) < -1.23);
    }
    #[test]
    fn loaded_tracks_dig_while_the_chassis_is_stationary() {
        let mut g = crate::game::Game::new();
        let mut soil = Soil::new(N, STEP);
        g.ground.follow(g.dozer.pos);
        let t = &mut g.ground;
        t.cells.fill([0., -0.8]);
        t.original.fill(0.);
        t.native_surface.fill(0.);
        t.strength.fill(0.095);
        g.dozer_active = true;
        g.dozer.lift = -0.17;
        g.align();
        let start = g.dozer.pos;
        let edge = g.dozer.blade().w_axis.x;
        for (k, c) in g.ground.cells.iter_mut().enumerate() {
            if coord(k % N) + g.ground.origin.x > edge - 0.6 {
                c[1] = 0.;
            }
        }
        let before = volume(&g.ground);
        let track = start + Vec2::Y * TRACK_Z;
        let mut one = 0.;
        for i in 1..=240 {
            g.step(
                crate::game::Input {
                    drive: 1.,
                    ..Default::default()
                },
                1. / 60.,
                &mut soil,
            );
            if i == 60 {
                one = -g.ground.height(track);
            }
        }
        let depth = -g.ground.height(track);
        println!("Blocked dozer on soft ground: 1 s {:.2} cm, 4 s {:.2} cm, belt {:.3} m, chassis {:.3} m, body sank {:.2} cm",one*100.,depth*100.,g.dozer.travel,g.dozer.pos.distance(start),-100.*g.dozer.body.w_axis.y);
        assert!(one > 0.025 && depth > one + 0.032);
        assert!(g.dozer.travel > 2.5 && g.dozer.pos == start);
        assert!(g.dozer.body.w_axis.y < -0.045);
        assert!(g.ground.cells.iter().all(|c| c[0] >= c[1]));
        assert!(
            (volume(&g.ground) - before).abs() < 0.00015,
            "mass error {} m3",
            volume(&g.ground) - before
        );
    }
    #[test]
    fn sinkage_depends_on_soil_speed_and_scrub() {
        let mut t = Terrain::new();
        t.original.fill(0.);
        t.native_surface.fill(0.);
        t.cells.fill([0., -0.8]);
        let pass = |firm: f32, speed: f32, dt: f32| {
            let mut t = t.clone();
            t.strength.fill(firm);
            let mut x = -2.;
            while x < 2. {
                t.crawl(
                    Vec2::X * x,
                    Vec2::X,
                    x,
                    TreadMotion {
                        ground_speed: speed,
                        belt_speed: speed,
                        turn_speed: 0.,
                        yaw_rate: 0.,
                        dt,
                        dozer: true,
                    },
                );
                x += dt * speed;
            }
            assert!(volume(&t).abs() < 0.00005);
            -t.height(Vec2::Y * TRACK_Z)
        };
        let slow = pass(0.09, 0.65, 1. / 60.);
        let fast = pass(0.09, 2.7, 1. / 60.);
        let firm = pass(0.75, 0.65, 1. / 60.);
        println!(
            "No slip: soft 0.65 m/s {:.2} cm, soft 2.7 m/s {:.2} cm, hard 0.65 m/s {:.2} cm",
            100. * slow,
            100. * fast,
            100. * firm
        );
        assert!(slow > fast + 0.01 && fast > firm + 0.02);
        assert!((slow - pass(0.09, 0.65, 1. / 120.)).abs() < 0.0004);
        t.strength.fill(0.09);
        let mut straight = t.clone();
        let mut motion = TreadMotion {
            ground_speed: 0.,
            belt_speed: 0.,
            turn_speed: 0.,
            yaw_rate: 0.,
            dt: 1. / 60.,
            dozer: true,
        };
        t.crawl(Vec2::ZERO, Vec2::X, 0., motion);
        assert_eq!(t.cells, straight.cells);
        for i in 0..120 {
            let angle = -i as f32 * 0.65 * motion.dt;
            motion.turn_speed = 0.80;
            motion.yaw_rate = 0.65;
            t.crawl(Vec2::ZERO, Vec2::from_angle(angle), 0., motion);
            motion.turn_speed = 0.;
            motion.yaw_rate = 0.;
            motion.ground_speed = 0.65;
            motion.belt_speed = 0.65;
            straight.crawl(Vec2::ZERO, Vec2::from_angle(angle), 0., motion);
            motion.ground_speed = 0.;
            motion.belt_speed = 0.;
        }
        let cut = |t: &Terrain| {
            t.cells
                .iter()
                .map(|c| (-c[0]).max(0.) * VOLUME)
                .sum::<f32>()
        };
        assert!(cut(&t) > 1.15 * cut(&straight));
        assert!(volume(&t).abs() < 0.00005);
    }
    #[test]
    fn track_ruts_displace_soil_and_harden() {
        let mut t = Terrain::new();
        t.original.fill(0.);
        t.native_surface.fill(0.);
        t.cells.fill([0., -0.8]);
        t.strength.fill(0.20);
        let before = volume(&t);
        let at = Vec2::Y * TRACK_Z;
        let hardness = t.resistance(at);
        let rut = sample_idx(at.x) + sample_idx(at.y) * N;
        let rock = rut + 2;
        let gap = rut - 2;
        t.cells[rock] = [0., 0.];
        t.cells[gap] = [-0.45, -0.8];
        t.tracks(Vec2::ZERO, Vec2::X, 0.);
        let first = -t.cells[rut][0];
        assert!(first > 0. && t.resistance(at) > hardness);
        assert!(t.cells.iter().any(|c| c[0] > 0.));
        for _ in 0..30 {
            t.tracks(Vec2::ZERO, Vec2::X, 0.);
        }
        let start = t.cells[rut][0];
        t.tracks(Vec2::ZERO, Vec2::X, 0.);
        let last = start - t.cells[rut][0];
        println!(
            "Rut sample at 32 contact steps: {:.2} mm, first {:.2} mm, last {:.2} mm",
            -1000. * t.cells[rut][0],
            1000. * first,
            1000. * last
        );
        assert!(last > 0. && last < 0.25 * first);
        assert_eq!(t.cells[rock][0], 0.);
        assert_eq!(t.cells[gap][0], -0.45);
        assert_eq!(t.prints[gap], 0.);
        assert!(t.prints.iter().all(|v| (0.0..=1.0).contains(v)));
        assert!((volume(&t) - before + 0.45 * VOLUME as f64).abs() < 0.00001);
    }
    #[test]
    fn repeated_reversals_make_shallow_stable_ruts() {
        let mut t = Terrain::new();
        t.original.fill(0.);
        t.native_surface.fill(0.);
        t.cells.fill([0., -0.8]);
        t.strength.fill(0.20);
        let before = volume(&t);
        let mut peak_change = 0.;
        let mut previous = Vec::new();
        for pass in 0..24 {
            for i in 0..=48 {
                let x = (if pass % 2 == 0 { i } else { 48 - i }) as f32 * STEP - 3.;
                t.tracks(Vec2::X * x, Vec2::X, x);
            }
            if pass == 7 {
                previous = t.cells.clone();
            }
        }
        for (k, (&[h, _], prev)) in t.cells.iter().zip(previous).enumerate() {
            assert!((-0.023..0.035).contains(&h), "rut or berm {h} m");
            // Only the middle stretch sees the whole footprint on
            // every pass. The ends get partial pressure as we reverse.
            if coord(k % N).abs() <= 1. {
                peak_change = f32::max(peak_change, (h - prev[0]).abs());
            }
        }
        assert!(t.height(Vec2::Y * TRACK_Z) < -0.018);
        assert!(peak_change < 0.0015, "late change {peak_change} m");
        assert!((volume(&t) - before).abs() < 0.00001);
    }

    #[test]
    fn crossing_tracks_do_not_reopen_compacted_shoulders() {
        let mut t = Terrain::new();
        t.original.fill(0.);
        t.native_surface.fill(0.);
        t.cells.fill([0., -0.8]);
        t.strength.fill(0.20);
        let before = volume(&t);
        let mut last = t.prints.clone();
        for turn in 0..12 {
            for step in 0..48 {
                let yaw = step as f32 * std::f32::consts::TAU / 48.;
                t.tracks(Vec2::ZERO, Vec2::from_angle(yaw), 0.);
            }
            assert!(t.prints.iter().zip(&last).all(|(a, b)| a >= b));
            last.copy_from_slice(&t.prints);
            assert!(t.cells.iter().all(|c| c[0] >= -0.023), "turn {turn}");
        }
        assert!((volume(&t) - before).abs() < 0.00001);
    }

    #[test]
    fn blade_holds_a_bank_and_releases_it_when_raised() {
        use glam::{vec3, Mat4};
        let mut soil = Soil::new(N, STEP);
        let mut t = Terrain::new();
        t.follow(Vec2::new(136., -64.));
        let center = N / 2 * (N + 1);
        let fill = |t: &mut Terrain, height| {
            t.native_surface.fill(0.);
            t.cells.fill([0., -1.]);
            for row in t.cells.as_chunks_mut::<N>().0 {
                for cell in &mut row[N / 2 + 1..] {
                    cell[0] = height;
                }
            }
            t.remaining = 1;
        };
        let lip = Mat4::from_translation(vec3(t.origin.x + STEP * 0.5, 0., t.origin.y));
        fill(&mut t, 0.75);
        let before = volume(&t);
        t.step(&mut soil, lip);
        assert!((volume(&t) - before).abs() < 0.00001);
        // Includes both diagonals. Outside the blade width soil escapes.
        assert_eq!(t.cells[center][0], 0.);
        assert!(t.cells[center + 21 * N][0] > 0.01);
        t.remaining = 0;
        t.step(&mut soil, Mat4::from_translation(glam::Vec3::Y) * lip);
        assert!(t.cells[center][0] > 0.01);
        assert!((volume(&t) - before).abs() < 0.00001);
        fill(&mut t, 1.8);
        t.step(&mut soil, lip);
        assert!(t.cells[center][0] > 0.01, "overflow above blade");
        fill(&mut t, 0.6);
        t.step(&mut soil, lip * Mat4::from_rotation_x(0.20));
        assert!(t.cells[center - 8 * N][0] > 0.01, "raised corner");
        assert_eq!(t.cells[center + 8 * N][0], 0., "embedded corner");
        fill(&mut t, 0.6);
        let before = volume(&t);
        t.step(&mut soil, lip * Mat4::from_rotation_y(0.47));
        assert!((volume(&t) - before).abs() < 0.00001);
    }

    #[test]
    fn a_windrow_cannot_flow_through_the_steel_cheek() {
        let mut soil = Soil::new(N, STEP);
        let mut t = Terrain::new();
        t.cells.fill([0., -1.]);
        t.native_surface.fill(0.);
        let mid = N / 2 * (N + 1);
        // z=2.0 is outside the 1.98 m edge. One column of fill
        // touches both end plates from the outside, 25 cm behind.
        for k in [mid + 16 * N - 2, mid - 16 * N - 2] {
            t.cells[k][0] = 0.60;
        }
        let before = volume(&t);
        t.remaining = 1;
        t.step(&mut soil, glam::Mat4::IDENTITY);
        for k in [mid + 15 * N - 2, mid - 15 * N - 2] {
            assert_eq!(t.cells[k][0], 0.);
        }
        assert!(t.cells[mid + 17 * N - 2][0] > 0.);
        assert!((volume(&t) - before).abs() < 0.00001);
    }

    #[test]
    fn loose_cover_slides_down_an_otherwise_stable_bank() {
        let mut soil = Soil::new(N, STEP);
        let mut t = Terrain::new();
        let k = N / 2 * (N + 1);
        t.native_surface.fill(0.);
        t.cells.fill([0.25, -1.]);
        t.native_surface[k] = 0.45;
        t.cells[k][0] = 0.70;
        let before = volume(&t);
        t.settle(&mut soil, 1);
        assert!(t.cells[k][0] < 0.70 && t.cells[k][0] >= 0.45);
        assert!(t.cells[k + 1][0] > 0.25);
        assert!((volume(&t) - before).abs() < 0.00001);
    }

    #[test]
    fn unrelated_work_cannot_start_a_stockpile_sliding() {
        let mut soil = Soil::new(N, STEP);
        let mut t = Terrain::new();
        let heap = Vec2::new(12., 9.);
        let before = t.cells.clone();
        t.deposit(Vec2::ZERO, 0.1, 0.32);
        t.settle(&mut soil, 16);
        for (k, _) in t.brush(heap, 4.) {
            assert_eq!(t.cells[k], before[k]);
        }
    }

    #[test]
    fn gpu_static_banks_and_materials() {
        let mut soil = Soil::new(N, STEP);
        let mut t = Terrain::new();
        // An undisturbed bank has no loose stockpile on its surface.
        t.native_surface.clone_from(&t.original);
        let initial = t.cells.clone();
        t.settle(&mut soil, 16);
        assert_eq!(initial, t.cells, "untouched ground must not slump");
        let center = (N / 2) * (N + 1);
        // An undercut exposes the donor material. 120 mm over a diagonal
        // is steep enough for sand but below the threshold for stiff clay.
        let mut collapse = |native: f32, compaction: f32| {
            t.native_surface.fill(0.);
            t.cells.fill([-0.120, -0.2]);
            t.cells[center][0] = 0.;
            t.strength.fill(native);
            t.prints.fill(compaction);
            let before = volume(&t);
            t.settle(&mut soil, 1);
            assert!((volume(&t) - before).abs() < 0.000001);
            (-t.cells[center][0], t.cells[center + N + 1][0] + 0.12)
        };
        let sand = collapse(0.09, 0.);
        let gravel = collapse(0.38, 0.);
        let clay = collapse(0.75, 0.);
        let packed = collapse(0.09, 1.);
        println!("First undercut step [drop, diagonal rise] m: sand {sand:?}, gravel {gravel:?}, clay {clay:?}, packed sand {packed:?}");
        assert!(sand.0 > gravel.0 && gravel.0 > clay.0);
        assert!(sand.1 > 0. && clay.1 == 0.);
        assert!(packed.0 < sand.0);
    }
    #[test]
    fn gpu_relaxation() {
        let mut soil = Soil::new(N, STEP);
        let mut t = Terrain::new();
        let before = volume(&t);
        let excavated = t.fracture(Vec2::new(6., 0.));
        t.deposit(Vec2::new(3., 4.), excavated, 1.35);
        let old = t.cells.clone();
        t.settle(&mut soil, 64);
        println!("{} | change = {:.6} m3", soil.device, volume(&t) - before);
        assert_ne!(old, t.cells);
        assert!((volume(&t) - before).abs() < 0.002);
        assert!(t.cells.iter().all(|v| v[0].is_finite() && v[0] >= v[1]));
    }
}
