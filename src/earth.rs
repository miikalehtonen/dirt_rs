//! Conservative exchange between terrain, cutting edge, bucket and free soil.
//! Volumes are measured in m³ of in-place soil. The display particles in
//! Game::parts have no influence on these transfers.
use crate::{
    game::{Game, CAP},
    terrain::{smooth, Terrain, STEP, VOLUME},
};
use glam::{vec2, vec3, Vec2, Vec3, Vec3Swizzles};

pub const LANES: usize = 8;
const INNER: f32 = 1.13;
const WIDTH: f32 = 1.24;
const PER_LANE: f32 = CAP / LANES as f32;

#[derive(Clone, Copy, Default)]
pub struct Bucket {
    pub lanes: [f32; LANES],
}
impl Bucket {
    #[cfg(test)]
    pub fn uniform(volume: f32) -> Self {
        Self {
            lanes: [volume / LANES as f32; LANES],
        }
    }

    fn volume(&self) -> f32 {
        // Pairwise reduction keeps every representable uniform volume exact.
        let [a, b, c, d, e, f, g, h] = self.lanes;
        ((a + b) + (c + d)) + ((e + f) + (g + h))
    }
    fn receive(&mut self, z: f32, volume: f32) -> f32 {
        let i = lane(z, INNER);
        let room = (CAP - self.volume()).min(1.16 * PER_LANE - self.lanes[i]);
        let accepted = volume.min(room.max(0.));
        self.lanes[i] += accepted;
        accepted
    }

    /// The difference in free-surface heights must exceed the angle of
    /// repose before a pair can exchange soil. A small corner load stays put.
    pub fn settle(&mut self, cross_slope: f32, dt: f32) {
        let dx = INNER / LANES as f32;
        let area = 0.96 * dx;
        let mut flux = [0.; LANES - 1];
        for (f, v) in flux.iter_mut().zip(self.lanes.windows(2)) {
            let dh = (v[0] - v[1]) / area - dx * cross_slope;
            let mobile = (dh.abs() - 0.65 * dx).max(0.);
            let transfer = mobile.copysign(dh) * area * (dt * 16.).min(0.4);
            *f = transfer.clamp(-v[1] * 0.5, v[0] * 0.5);
        }
        for (i, v) in flux.iter().enumerate() {
            self.lanes[i] -= v;
            self.lanes[i + 1] += v;
        }
    }
}

fn lane(offset: f32, width: f32) -> usize {
    (((offset / width + 0.5) * LANES as f32) as usize).min(LANES - 1)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Origin {
    Blade,
    Flank,
    CuttingEdge,
    Loose,
    Bucket,
}

#[derive(Clone, Copy)]
pub struct Grain {
    pub p: Vec3,
    pub v: Vec3,
    pub volume: f32,
    pub seed: f32,
    origin: Origin,
    contacts: u8,
}

#[derive(Clone, Copy)]
pub struct Lip {
    pub center: Vec3,
    pub across: Vec3,
}
impl Lip {
    fn at(self, width: f32) -> Vec3 {
        self.center + self.across * width
    }
}

/// Short-range inelastic collisions between volume parcels. Sort along X
/// so distant parcels never reach the pair solver. All impulses are weighted
/// by the two volumes, including simultaneous contacts in a dense stream.
fn collide(grains: &mut [Grain], dt: f32) {
    if grains.len() < 2 {
        return;
    }
    grains.sort_unstable_by(|a, b| a.p.x.total_cmp(&b.p.x));
    let radius = |p: &Grain| 0.41 * p.volume.cbrt();
    let max_r = grains.iter().map(radius).fold(0., f32::max);
    for i in 1..grains.len() {
        let (left, right) = grains.split_at_mut(i);
        let b = &mut right[0];
        let r = radius(b);
        for a in left.iter_mut().rev() {
            let d = b.p - a.p;
            if d.x > r + max_r {
                break;
            }
            let d2 = d.length_squared();
            if d2 > (r + max_r).powi(2) || d2 < 1e-12 {
                continue;
            }
            let gap = d2.sqrt();
            let overlap = r + radius(a) - gap;
            if overlap <= 0. {
                continue;
            }
            let n = d / gap;
            let rel = b.v - a.v;
            let vn = rel.dot(n);
            let j = ((overlap * 0.115 / dt).min(0.65) - vn * 1.04).max(0.);
            let friction = ((rel - n * vn) * 0.27).clamp_length_max(0.46 * j);
            let impulse = n * j - friction;
            let inv = 1. / (a.volume + b.volume);
            a.v -= impulse * (b.volume * inv);
            b.v += impulse * (a.volume * inv);
        }
    }
}

// Divide a lane into irregular clods while conserving its residual exactly.
fn piece(remaining: f32, count: usize, seed: f32) -> f32 {
    if count == 1 {
        remaining
    } else {
        remaining / count as f32 * (0.47 + 1.06 * seed)
    }
}

impl Terrain {
    /// Integrate the ruled surface swept between successive lip positions.
    /// No stationary brush and no extrapolation below the cutting edge.
    fn slice(&mut self, a: Lip, b: Lip, strength: f32) -> [f32; LANES] {
        let chord = b.center - a.center;
        let path = chord.length() + WIDTH * 0.5 * b.across.distance(a.across);
        if path < 1e-5 {
            return [0.; LANES];
        }
        let mid = (a.center + b.center) * 0.5;
        let mut wedge = Vec::with_capacity(48);
        let across = (a.across + b.across).xz().normalize_or_zero();
        let delta = chord.xz();
        let normal = across.perp();
        let span = delta.dot(normal);
        // During a pull the tooth breaks a wedge ahead of its own depth.
        for (k, v) in self.brush(mid.xz(), 0.78 + path * 0.5) {
            let along = v.dot(normal);
            let edge = (along.abs() - span.abs() * 0.5).max(0.);
            let bevel = 0.075 + STEP * 0.5;
            if edge >= bevel {
                continue;
            }
            let t = if span.abs() > 0.00001 {
                (0.5 + along / span).clamp(0., 1.)
            } else {
                1.
            };
            let side = a.across.lerp(b.across, t);
            let lateral = (v - delta * (t - 0.5)).dot(across) / side.xz().length().max(0.65);
            if lateral.abs() >= WIDTH * 0.5 {
                continue;
            }
            let y = a.at(lateral).lerp(b.at(lateral), t).y;
            let motion = b.at(lateral) - a.at(lateral);
            let budget = motion.xz().length() * (3.52 - 1.53 * strength)
                + (-motion.y).max(0.) * (1.12 - 0.42 * strength);
            let teeth = (lateral / 0.248).round() * 0.248;
            let between = smooth(0.037, 0.11, (lateral - teeth).abs());
            let cut_height = y + 0.052 * between + edge * 0.72;
            let [h, bed] = self.cells[k];
            let penetration = (h - cut_height.max(bed)).max(0.);
            if penetration <= 0. {
                continue;
            }
            let depth = penetration.min(budget * (1. - smooth(0.04, bevel, edge)));
            if depth <= 0. {
                continue;
            }
            wedge.push((k, depth, lateral));
        }
        // The entire cut becomes moving material. The bucket will only
        // receive a parcel after it crosses the moving mouth in transit().
        let mut cut = [0.; LANES];
        for (k, depth, lateral) in wedge {
            let [h, bed] = self.cells[k];
            let new = (h - depth).max(bed);
            cut[lane(lateral, WIDTH)] += (h - new) * VOLUME;
            self.cells[k][0] = new;
            self.prints[k] = 0.;
        }
        if cut.iter().any(|&v| v > 0.) {
            self.remaining = self.remaining.max(28);
            self.dirty = true;
        }
        cut
    }
}

impl Game {
    pub fn load(&self) -> f32 {
        self.bucket.volume()
    }
    pub fn lip(&self) -> Lip {
        Lip {
            center: self.tip(),
            across: (self.head() * crate::machine::bucket_frame(self.pose, self.tilt))
                .transform_vector3(Vec3::Z),
        }
    }
    pub fn ease_cut(&mut self) {
        let lip = self.lip();
        let top = self.ground.height(lip.center.xz());
        let strength = self.ground.resistance(lip.center.xz());
        let max_depth = if self.load() >= CAP - 0.002 {
            0.064
        } else {
            0.58 - 0.315 * strength
        };
        let mut correction = (top - max_depth - lip.center.y).max(0.);
        for offset in [-0.55, 0., 0.55] {
            let q = lip.at(offset);
            let k = self
                .ground
                .brush(q.xz(), STEP)
                .min_by(|a, b| a.1.length_squared().total_cmp(&b.1.length_squared()));
            if let Some((i, _)) = k {
                correction = correction.max(self.ground.cells[i][1] - q.y);
            }
        }
        if correction > 0. {
            let current = crate::machine::tip(self.pose);
            let y = (current.y + correction).min(crate::game::LIFT[1]);
            self.pose = crate::game::pose_for(current.x, y, self.pose.bucket);
            self.lift = y.clamp(crate::game::LIFT[0], crate::game::LIFT[1]);
        }
    }
    pub fn engage(&mut self, old: Lip, dt: f32) {
        let end = self.lip();
        let d = end.center - old.center;
        let direction = self.head().transform_vector3(Vec3::X);
        let inward = -d.dot(direction);
        let downward = -d.y;
        let pulling = inward > 0.00001 || (downward > 0.00001 && inward >= -0.25 * downward);
        let roll = end.across.distance(old.across);
        if roll < 1e-5
            && (d.length_squared() < 1e-10 || (downward < 0. && d.xz().length() < 0.0001))
        {
            return;
        }
        let strength = self.ground.resistance(end.center.xz());
        let cut = self.ground.slice(old, end, strength);
        let total: f32 = cut.iter().sum();
        if total <= 0. {
            return;
        }
        self.gravel = (total / (dt * 0.66)).clamp(0.13, 1.);
        if total > 0.002 {
            self.particles(end.center, 2, false);
        }
        let forward = d.xz().try_normalize().unwrap_or(-direction.xz());
        let velocity = ((d.length() + 0.5 * WIDTH * roll) / dt).min(3.2);
        let can_fill = pulling && self.pose.bucket < -1.32 && self.load() < CAP;
        // A broken wedge rolls up the front of the cutting edge. Its centre
        // lags the tool; its outer shoulders can escape around the cheeks.
        for (j, v) in cut.into_iter().enumerate() {
            if v <= 0. {
                continue;
            }
            let n = (v / 0.00115).ceil() as usize;
            let mut left = v;
            for k in 0..n {
                let t = self.random();
                let seed = self.random();
                let f = self.random();
                let z = ((j as f32 + (k as f32 + t) / n as f32) / LANES as f32 - 0.5) * WIDTH;
                let side = smooth(0.32, 0.62, z.abs());
                let here = end.at(z);
                let xz = here.xz() + forward * (0.065 + 0.155 * seed);
                let ground = self.ground.height(xz);
                let h = ground.max(here.y) + 0.036 + 0.09 * f;
                let push = if can_fill { 0.06 + side * 0.23 } else { 0.71 };
                let lateral = (0.26 + velocity * 0.43) * side * z.signum();
                let drift = forward * ((0.15 + velocity) * push) + end.across.xz() * lateral;
                let amount = piece(left, n - k, seed);
                left -= amount;
                self.grains.push(Grain {
                    p: vec3(xz.x, h, xz.y),
                    v: vec3(
                        drift.x,
                        (0.68 + velocity * 0.6) * (0.64 + 0.61 * t),
                        drift.y,
                    ),
                    volume: amount,
                    seed,
                    contacts: 0,
                    origin: if can_fill {
                        Origin::CuttingEdge
                    } else {
                        Origin::Loose
                    },
                });
            }
        }
    }
    /// Discharge at the actual lip. Horizontal velocity is inherited from
    /// simultaneous swing, travel and arm motion. There is no target argument.
    pub fn unload(&mut self, old: Lip, dt: f32) {
        if self.load() <= 0. {
            return;
        }
        let lip = self.lip();
        let slope =
            self.head()
                .transform_vector3(vec3(self.pose.bucket.cos(), self.pose.bucket.sin(), 0.));
        let out = slope.cross(lip.across);
        let gravity_open = (-slope.y).max(0.);
        // Only material above the local supporting rim is free to spill.
        // Measure inclination in world space, including crawler pitch.
        let closure = out.y.atan2(-slope.y);
        let retained = PER_LANE * smooth(-0.051, 1.00, closure);
        let rate = dt * gravity_open * (1.55 + 1.48 * (self.load() / CAP).sqrt()) / LANES as f32;
        for j in 0..LANES {
            let z = ((j as f32 + 0.5) / LANES as f32 - 0.5) * INNER;
            let support = (retained * (1. + lip.across.y * z * 0.44)).clamp(0., PER_LANE);
            let amount = (self.bucket.lanes[j] - support).clamp(0., rate);
            if amount <= 0. {
                continue;
            }
            self.bucket.lanes[j] -= amount;
            self.gravel = 1.;
            let count = (amount / 0.00105).ceil() as usize;
            let mut left = amount;
            for i in 0..count {
                let rnd = self.random();
                let w = z + ((i as f32 + rnd) / count as f32 - 0.5) * INNER / LANES as f32;
                let seed = self.random();
                let gap = self.random();
                let drift = (lip.at(w) - old.at(w)).clamp_length_max(3.1 * dt) / dt;
                let p = lip.at(w) - slope * (0.19 + 0.14 * seed) + out * (0.064 + 0.26 * gap);
                let v = drift * 0.88
                    + lip.across * ((rnd - 0.5) * 0.52)
                    + slope * (0.36 + seed * 0.67)
                    + out * (0.24 + 0.35 * gap)
                    - Vec3::Y * (0.23 + gap * 0.46);
                let volume = piece(left, count - i, seed);
                left -= volume;
                self.grains.push(Grain {
                    p,
                    v,
                    volume,
                    seed,
                    contacts: 0,
                    origin: Origin::Bucket,
                });
            }
        }
    }
    pub fn break_rock(&mut self, at: Vec2) {
        let y = self.ground.height(at);
        let volume = self.ground.fracture(at);
        let count = (volume / 0.024).ceil().clamp(200., 850.) as usize;
        for i in 0..count {
            let azimuth = i as f32 * 2.399963;
            let dir = vec2(azimuth.cos(), azimuth.sin());
            let seed = self.random();
            let t = self.random();
            let start = at + dir * (t.sqrt() * 1.85);
            let speed = dir * (0.48 + seed * 3.25);
            let p = vec3(start.x, y.max(self.ground.height(start)) + 0.085, start.y);
            self.grains.push(Grain {
                p,
                v: vec3(speed.x, 2.4 + 5.9 * t, speed.y),
                volume: volume / count as f32,
                seed,
                contacts: 0,
                origin: Origin::Loose,
            });
        }
        self.particles(vec3(at.x, y, at.y), 148, true);
    }
    /// Only actual ground contact transfers loose soil into the surface.
    pub fn transit(&mut self, dt: f32) {
        self.transit_from(dt, self.dozer.blade());
    }
    pub fn transit_from(&mut self, dt: f32, previous: glam::Mat4) {
        if self.grains.is_empty() {
            return;
        }
        collide(&mut self.grains, dt);
        let lip = self.lip();
        let slope =
            self.head()
                .transform_vector3(vec3(self.pose.bucket.cos(), self.pose.bucket.sin(), 0.));
        let out = slope.cross(lip.across);
        let blade = grading::Face::new(self.dozer.blade());
        let drive = blade.velocity(previous, dt);
        let bucket = &mut self.bucket;
        let ground = &mut self.ground;
        self.grains.retain_mut(|grain| {
            let radius = (grain.volume * 0.23873).cbrt();
            let steps = (grain.v.length() * dt / (STEP * 0.65)).ceil().clamp(1., 6.) as u32;
            let t = dt / steps as f32;
            for _ in 0..steps {
                grain.v.y -= 9.81 * t;
                grain.p += grain.v * t;
                if grain.origin == Origin::CuttingEdge {
                    // In the moving bucket frame x measures the distance
                    // back from the tooth tips, y is positive outside the mouth.
                    let q = grain.p - lip.center;
                    let back = -q.dot(slope);
                    let face = q.dot(out);
                    let z = q.dot(lip.across);
                    if z.abs() < INNER * 0.5
                        && (0.19..1.37).contains(&back)
                        && (-0.56..0.045).contains(&face)
                    {
                        let amount = bucket.receive(z, grain.volume);
                        grain.volume -= amount;
                        if grain.volume <= 0. {
                            return false;
                        }
                        // Rejected volume is redirected around the closed cheek.
                        grain.origin = Origin::Loose;
                        grain.v += out * 0.72 + lip.across * z.signum() * 0.86;
                    }
                }
                if matches!(grain.origin, Origin::Blade | Origin::Flank) {
                    blade.constrain(grain, radius);
                }
                let xz = grain.p.xz();
                let h = ground.height(xz);
                if grain.p.y > h + radius * 0.36 {
                    continue;
                }
                let gradient = |d| ground.height(xz - d) - ground.height(xz + d);
                let n = vec3(
                    gradient(Vec2::X * STEP),
                    2. * STEP,
                    gradient(Vec2::Y * STEP),
                )
                .normalize();
                let speed = grain.v.dot(n);
                let tangent = grain.v - speed * n;
                if matches!(grain.origin, Origin::Blade | Origin::Flank) {
                    // A clod rides up the compressed wedge, then rolls
                    // downhill under gravity. Dissipate speed per second of
                    // contact, independent of the integration subdivision.
                    let friction = (1. - 2.45 * t).max(0.);
                    grain.v = tangent * friction - n * speed.min(0.) * 0.035;
                    blade.entrain(grain, n, drive, t);
                    grain.p.y = h + radius * 0.43;
                    grain.contacts += 1;
                    if grain.contacts >= 24 || grain.v.length_squared() < 0.10 {
                        let spread = (radius * 2.35).clamp(0.18, 0.34);
                        ground.deposit(blade.landing(grain, spread), grain.volume, spread);
                        return false;
                    }
                    continue;
                }
                let bounce = 0.064 + 0.11 * ground.resistance(xz);
                // Tangential sliding carries material downhill, especially on rock.
                grain.v = tangent * 0.51 - n * speed.min(0.) * bounce;
                grain.p.y = h + radius * 0.38;
                grain.contacts += 1;
                if grain.contacts >= 4 || grain.v.length_squared() < 0.49 {
                    ground.deposit(xz, grain.volume, (radius * 1.72).clamp(0.17, 0.38));
                    return false;
                }
            }
            true
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{game::pose_for, terrain::N};
    fn volume(g: &Game) -> f64 {
        g.ground.cells.iter().map(|p| p[0] as f64).sum::<f64>() * VOLUME as f64
            + g.load() as f64
            + g.grains.iter().map(|p| p.volume as f64).sum::<f64>()
    }
    fn lip(x: f32, y: f32) -> Lip {
        Lip {
            center: vec3(x, y, 0.),
            across: Vec3::Z,
        }
    }
    #[test]
    fn swept_edge_respects_width_capacity_and_rock() {
        let mut g = Game::new();
        g.ground.cells.fill([0., -0.18]);
        let rock = (N / 2) * (N + 1);
        g.ground.cells[rock] = [0., 0.];
        let a = lip(0.6, -0.6);
        let b = lip(-0.4, -0.6);
        assert_eq!(g.ground.slice(a, a, 0.2), [0.; LANES]);
        let moved = g.ground.slice(a, b, 0.2).iter().sum::<f32>();
        assert!(moved > 0.1);
        assert!((volume(&g) + moved as f64).abs() < 1e-6);
        assert_eq!(g.ground.cells[rock], [0., 0.]);
        assert!(g.ground.cells[rock - 1][0] < -0.1);
        assert_eq!(g.ground.cells[rock + 6 * N][0], 0.);
        assert!(g.ground.cells.iter().all(|[h, bed]| h >= bed));
        let mut bucket = Bucket::uniform(CAP - 0.08);
        for z in [-0.52, -0.39, -0.25, -0.11, 0.11, 0.25, 0.39, 0.52] {
            bucket.receive(z, 0.03);
        }
        assert!((bucket.volume() - CAP).abs() < 1e-6);
        assert!(bucket.receive(0., 1.) < 1e-6);
    }
    #[test]
    fn bucket_pressure_without_motion_never_digs() {
        let mut g = Game::new();
        g.pose = pose_for(6., -0.3, -1.92);
        let before = g.ground.cells.clone();
        let lip = g.lip();
        for _ in 0..60 {
            g.engage(lip, 1. / 60.);
        }
        assert_eq!(g.load(), 0.);
        assert!(g.grains.is_empty());
        assert_eq!(before, g.ground.cells);
    }
    #[test]
    fn one_sided_bank_moves_before_it_can_enter_the_bucket() {
        let mut g = Game::new();
        // An isolated strip of material at the right side of the mouth.
        // The opposite half is too low to be touched by a tooth.
        g.ground.cells.fill([0., -0.5]);
        for row in N / 2 - 7..=N / 2 + 7 {
            for x in N / 2 + 37..N / 2 + 61 {
                g.ground.cells[row * N + x] = [-0.42, -0.5];
            }
        }
        for row in (N / 2 + 2)..=(N / 2 + 5) {
            for x in N / 2 + 40..N / 2 + 58 {
                g.ground.cells[row * N + x] = [0., -0.42];
            }
        }
        g.align();
        g.pose = pose_for(6.6, -0.22, -1.82);
        let before = volume(&g);
        let dt = 1. / 60.;
        let mut max_wedge = 0_f32;
        let mut scattered = 0_f32;
        let mut first = 0;
        for i in 1..=57 {
            let old = g.lip();
            g.pose = pose_for(6.6 - i as f32 * 0.021, -0.22, -1.82 - 0.008 * i as f32);
            g.engage(old, dt);
            if i == 1 {
                assert!(g.load() == 0. && !g.grains.is_empty());
                assert!(g.grains.iter().all(|grain| grain.p.z >= 0.));
            }
            g.bucket.settle(g.lip().across.y, dt);
            g.transit(dt);
            if g.load() > 0. && first == 0 {
                first = i;
            }
            max_wedge = max_wedge.max(g.grains.iter().map(|p| p.volume).sum());
            scattered = scattered.max(
                g.grains
                    .iter()
                    .filter(|p| p.p.z > 0.62)
                    .map(|p| p.volume)
                    .sum(),
            );
            assert!((volume(&g) - before).abs() < 2e-5);
        }
        let left: f32 = g.bucket.lanes[..4].iter().sum();
        println!("Bank: first fill step {first}, peak loose {max_wedge:.5}, beyond cheek {scattered:.5}, left {left:.5}, right {:.5} m3",g.load()-left);
        assert!(first > 1 && max_wedge > 0.01 && scattered > 0.001);
        assert!(g.load() > 0.01 && left < 0.15 * g.load());
        for _ in 0..180 {
            g.transit(dt);
        }
        assert!(g.grains.is_empty());
        assert!((volume(&g) - before).abs() < 2e-5);
    }
    #[test]
    fn corner_residue_and_local_discharge() {
        let mut g = Game::new();
        let dt = 1. / 60.;
        g.bucket.lanes[7] = 0.008;
        g.pose = pose_for(5.5, 2., -2.85);
        for _ in 0..120 {
            g.bucket.settle(0., dt);
            g.unload(g.lip(), dt);
        }
        assert_eq!(g.bucket.lanes[7], 0.008);
        assert!(g.grains.is_empty());
        g.pose = pose_for(5.5, 2., -1.10);
        let lip = g.lip();
        for _ in 0..20 {
            g.unload(lip, dt);
        }
        assert_eq!(g.load(), 0.);
        assert!(g
            .grains
            .iter()
            .all(|p| (p.p - lip.center).dot(lip.across) > 0.42));
        assert!((g.grains.iter().map(|p| p.volume).sum::<f32>() - 0.008).abs() < 1e-7);
    }

    #[test]
    fn tilted_cut_follows_lower_corner_and_rendered_teeth() {
        for sign in [-1., 1.] {
            let mut g = Game::new();
            g.ground.cells.fill([0., -1.]);
            g.align();
            g.pose = pose_for(6.6, 0.06, -2.36);
            g.tilt = sign * 0.52;
            let lip = g.lip();
            let frame = crate::machine::transforms(g.pose, g.slew, 0., 0., g.tilt)[16];
            for tooth in -2..=2 {
                let z = tooth as f32 * 0.248;
                let tip = frame.transform_point3(vec3(crate::machine::BUCKET, 0., z));
                assert!(tip.distance(lip.at(z)) < 1e-5);
            }
            let mut cut = [0.; LANES];
            for i in 1..=30 {
                let previous = g.lip();
                g.pose = pose_for(6.6 - i as f32 * 0.024, 0.06, -2.36);
                let current = g.lip();
                let removed = g.ground.slice(previous, current, 0.2);
                for (v, q) in cut.iter_mut().zip(removed) {
                    *v += q;
                }
            }
            let low: f32 = cut[..LANES / 2].iter().sum();
            let high: f32 = cut[LANES / 2..].iter().sum();
            println!("Tilt {sign:+}: left {low:.5}, right {high:.5} m3");
            assert!(low + high > 0.005);
            assert_eq!(if sign > 0. { high } else { low }, 0.);
        }
    }

    #[test]
    fn blade_push_moves_soil_without_scooping() {
        let mut g = Game::new();
        g.ground.cells.fill([0., -0.5]);
        g.align();
        g.pose = pose_for(5., -0.12, -1.15);
        let before = volume(&g);
        let dt = 1. / 60.;
        for i in 1..=42 {
            let old = g.lip();
            g.pose = pose_for(5. + i as f32 * 0.023, -0.12, -1.15);
            g.engage(old, dt);
            g.transit(dt);
        }
        for _ in 0..180 {
            g.transit(dt);
        }
        let mut ridge = 0.;
        let mut cut = 0.;
        for (i, p) in g.ground.cells.iter().enumerate() {
            if crate::terrain::coord(i % N) > 5.96 {
                ridge += p[0].max(0.) * VOLUME;
            }
            cut += (-p[0]).max(0.) * VOLUME;
        }
        println!("Blade: {cut:.5} m3 displaced, {ridge:.5} m3 in front");
        assert!(g.grains.is_empty() && g.load() == 0.);
        assert!((volume(&g) - before).abs() < 2e-5);
        assert!(ridge > 0.015 && cut > 0.06);
    }
    #[test]
    fn falling_load_changes_ground_only_at_impact() {
        let mut g = Game::new();
        let p = vec2(1.7, 5.55);
        g.slew = (-p.y).atan2(p.x);
        g.pose = pose_for(p.length(), 2.45, -1.01);
        g.bucket = crate::earth::Bucket::uniform(CAP);
        let before = volume(&g);
        let bed = g.ground.cells.clone();
        let mut peak = 0;
        for i in 0..220 {
            let old = g.lip();
            g.unload(old, 1. / 60.);
            g.transit(1. / 60.);
            if i == 12 {
                assert!(g.load() < CAP && !g.grains.is_empty());

                assert_eq!(g.ground.cells, bed);
            }
            peak = peak.max(g.grains.len());
            if i % 10 == 0 {
                assert!((volume(&g) - before).abs() < 0.00002);
            }
        }
        let landed = g
            .ground
            .cells
            .iter()
            .zip(&bed)
            .map(|(a, b)| (a[0] - b[0]) as f64 * VOLUME as f64)
            .sum::<f64>() as f32;
        println!(
            "Falling parcels peak {peak}, landed {:.6} m3, volume error {:.9} m3",
            landed,
            volume(&g) - before
        );
        assert!(g.grains.is_empty() && g.load() == 0.);
        assert!((landed - CAP).abs() < 0.00001);
    }
    #[test]
    fn collision_impulse_conserves_momentum() {
        let a = Grain {
            p: Vec3::ZERO,
            v: Vec3::X,
            volume: 0.004,
            seed: 0.5,
            origin: Origin::Bucket,
            contacts: 0,
        };
        let b = Grain {
            p: Vec3::X * 0.102,
            v: -Vec3::X,
            volume: 0.007,
            ..a
        };
        let mut grains = [a, b];
        let momentum = |q: &[Grain]| q.iter().map(|p| p.volume * p.v).sum::<Vec3>();
        let m = momentum(&grains);
        collide(&mut grains, 1. / 60.);
        assert!(grains[0].v.x < grains[1].v.x);
        assert!(m.distance(momentum(&grains)) < 1e-7);
    }
    #[test]
    fn blast_volume_flies_then_returns() {
        let mut g = Game::new();
        let start = volume(&g);
        g.break_rock(vec2(1.7, 5.55));
        let emitted = g.grains.iter().map(|p| p.volume).sum::<f32>();
        println!(
            "Blast launched {} parcels {:.5} m3",
            g.grains.len(),
            emitted
        );
        assert!(emitted > 6. && g.grains.len() > 200);
        assert!((volume(&g) - start).abs() < 0.00003);
        for _ in 0..400 {
            g.transit(1. / 60.);
        }

        assert!(g.grains.is_empty());
        assert!((volume(&g) - start).abs() < 0.00003);
    }
}

#[path = "grading.rs"]
mod grading;
