//! A blade has no bucket capacity. Everything cut in one step is present
//! either in the ridge, in the windrow or in a freely moving soil parcel.
use super::{Grain, Origin};
use crate::{
    dozer::{FACE, WIDTH},
    game::Game,
    terrain::{hash, smooth, STEP, VOLUME},
};
use glam::{vec3, Mat4, Vec2, Vec3, Vec3Swizzles, Vec4Swizzles};

const CHEEK: f32 = 0.54;
const HALF: f32 = WIDTH * 0.5;
const BANDS: usize = 24;
const BAND: f32 = WIDTH / BANDS as f32;

// Project the same barrier used by the OpenCL relaxation onto a
// rolling parcel. Once a clod has escaped around a corner, below the
// cutting edge or over the crest, it is in free flight.
pub(super) struct Face {
    edge: Vec3,
    axis: Vec2,
    half: f32,
    slope: f32,
    height: f32,
}
impl Face {
    pub(super) fn new(blade: Mat4) -> Self {
        let span = blade.z_axis.truncate().xz().length();
        Self {
            edge: blade.w_axis.truncate(),
            axis: blade.z_axis.truncate().xz() / span,
            half: HALF * span,
            slope: blade.z_axis.y / span,
            height: FACE * blade.y_axis.y,
        }
    }

    pub(super) fn constrain(&self, grain: &mut Grain, radius: f32) {
        let offset = grain.p - self.edge;
        let outward = -self.axis.perp();
        let along = offset.xz().dot(self.axis);
        let x = offset.xz().dot(outward);
        let level = offset.y - self.slope * along;
        if x >= radius {
            grain.origin = Origin::Blade;
            return;
        }
        if level < -radius || level > self.height + radius || x < -CHEEK - radius {
            grain.origin = Origin::Loose;
            return;
        }
        let (direction, overlap) =
            if grain.origin == Origin::Flank || along.abs() > self.half + radius {
                grain.origin = Origin::Flank;
                (self.axis * along.signum(), self.half + radius - along.abs())
            } else {
                (outward, radius - x)
            };
        if overlap > 0. {
            let push = vec3(direction.x, 0., direction.y);
            grain.p += push * overlap;
            grain.v -= push * grain.v.dot(push).min(0.);
        }
    }

    pub(super) fn landing(&self, grain: &Grain, radius: f32) -> Vec2 {
        let p = grain.p.xz();
        let r = p - self.edge.xz();
        let side = r.dot(self.axis);
        if grain.origin == Origin::Flank || side.abs() >= self.half + radius {
            return p + self.axis * side.signum() * (self.half + radius - side.abs()).max(0.);
        }
        let outward = -self.axis.perp();
        p + outward * (radius - r.dot(outward)).max(0.)
    }

    // Normal speed interpolated between the two corners, including yaw.
    pub(super) fn velocity(&self, previous: Mat4, dt: f32) -> Vec2 {
        let direction = -self.axis.perp();
        Vec2::new(
            (self.edge.xz() - previous.w_axis.xz()).dot(direction),
            -previous.z_axis.xz().dot(direction) * HALF / self.half,
        ) / dt
    }

    // A clod supported on the moving wedge receives a tangential
    // impulse up the slope. Beyond the crest momentum and gravity take
    // over. A stationary or retreating plate cannot add energy.
    pub(super) fn entrain(&self, grain: &mut Grain, n: Vec3, drive: Vec2, dt: f32) {
        let r = grain.p - self.edge;
        let z = r.xz().dot(self.axis);
        let speed = drive.x + z * drive.y;
        let outward = -self.axis.perp();
        let x = r.xz().dot(outward);
        if speed <= 0. || x <= 0. || x >= 0.38 || z.abs() > self.half {
            return;
        }
        let head = (r.y - z * self.slope).clamp(0., self.height);
        let grip = (1. - smooth(0.12, 0.38, x)) * smooth(0., 0.17, head);
        let flow = outward + self.axis * (z / self.half * 1.17 - self.slope);
        let dir = vec3(flow.x, 0., flow.y);
        let tangent = (dir - n * n.dot(dir)).normalize_or_zero();
        let lag = (1.74 * speed).min(4.5) - grain.v.dot(tangent);
        grain.v += tangent * lag.clamp(0., 18. * dt) * grip;
    }
}

impl Game {
    // Feed the compressed layer against the steel. The contact patch is
    // fixed by the grid resolution, never by the height of a pile ahead.
    // Nearby cells then fail under their own weight in the slope solver.
    fn feed_edge(&mut self, lip: Vec2, normal: Vec2, across: Vec2, slip: f32, volume: f32) {
        let centre = lip + normal * (1.68 * STEP) + across * slip * (0.92 * STEP);
        self.ground.deposit(centre, volume, 1.56 * STEP);
    }

    /// Integrate contact over the swept cutting edge. Distances are measured
    /// perpendicular to the blade, including a different velocity at each
    /// end while steering. Simply holding a lowered blade does no work.
    pub fn grade(&mut self, old: Mat4, new: Mat4, dt: f32) -> f32 {
        if dt <= 0. {
            return 0.;
        }
        let start = old.w_axis.truncate();
        let end = new.w_axis.truncate();
        let a = old.z_axis.truncate();
        let b = new.z_axis.truncate();
        let delta = end - start;
        let twist = b - a;
        let path = delta.xz().length() + HALF * twist.xz().length();
        if path < 1e-5 {
            return 0.;
        }
        let tangent = (a + b).xz().normalize_or_zero();
        let normal = -tangent.perp();
        let mid = start + delta * 0.5;
        let half_cell = STEP * 0.5 * normal.abs().element_sum();
        if half_cell < 1e-5 {
            return 0.;
        }

        // Separate flows allow the inside edge to back-drag through a
        // tight turn while the outside corner still pushes forwards.
        let mut flows = [[0f32; BANDS]; 2];
        let mut swept = 0.;
        let mut force = 0.;
        let radius = HALF + 0.5 * path + STEP;
        for (k, r) in self.ground.brush(mid.xz(), radius) {
            let x = r.dot(normal);
            if x.abs() > path * 0.5 + half_cell {
                continue;
            }
            // One projection onto the moving segment accounts for cross-
            // travel when a yawed blade pushes soil to one shoulder.
            let initial = r.dot(tangent) / (0.5 * (a + b).xz().length()).max(0.1);
            let span = (delta + twist * initial).xz().dot(normal);
            if span.abs() < 1e-6 {
                continue;
            }
            let t = (0.5 + x / span).clamp(0., 1.);
            let side = a.lerp(b, t);
            let z = (r - delta.xz() * (t - 0.5)).dot(tangent) / side.xz().dot(tangent).max(0.1);
            if z.abs() >= HALF {
                continue;
            }
            let span = (delta + twist * z).xz().dot(normal);
            let reverse = span < 0.;
            let s = x * span.signum();
            let from = s - half_cell;
            let to = s + half_cell;
            let begin = from.max(-0.5 * span.abs());
            let finish = to.min(0.5 * span.abs());
            if finish <= begin {
                continue;
            }
            let coverage = (finish - begin) / (2. * half_cell);
            swept += coverage;
            let edge = start.y + delta.y * t + side.y * z;
            let [h, bed] = self.ground.cells[k];
            if h <= edge {
                continue;
            }
            // The stencil overlaps a cell before the lip touches the
            // interpolated surface. Never let a high node on the far
            // side of that triangle trigger an early cut.
            if s > 0.5 * span.abs() && self.ground.height((end + b * z).xz()) <= edge {
                continue;
            }
            let resistance = self.ground.resistance(mid.xz() + r);
            let contact = (h - edge).min(FACE);
            let rock = ((bed - edge) * 12.).clamp(0., 1.);
            let pressure = contact * (1.45 + 2.3 * resistance) + rock;
            force += coverage * pressure.min(1.) * if reverse { 0.55 } else { 1. };

            // Remove the fraction of unpassed cell width crossed this tick.
            // Repeated sub-cell steps finish the cut at blade height without
            // multiplying the same penetration by the number of frames.
            let remaining = (finish - begin) / (to - begin);
            let native = self.ground.native_surface[k];
            let loose = (h - native).max(0.);
            let bite = if reverse {
                // Skim the loose fraction. A level, already cut surface
                // cannot lose the same layer each time the machine backs up.
                let ridge = (h - self.ground.height(mid.xz() + r - normal * 0.32)).max(0.);
                let skim =
                    (loose + ridge * 0.32 + (h - native + 0.005).clamp(0., 0.005)).min(0.046);
                contact.min(skim) * coverage
            } else {
                // Once the blade crosses a cell centre, the bank must be
                // on the forward side of the solid face. The shear-rate
                // limit applies to digging out native soil, not loose fill.
                let released = loose.min(contact);
                // Ramp up to a completed pass over the cell centre.
                // Releasing half a column on a single tick at the centre
                // would send a periodic ridge down a straight blade.
                let roll = if s > begin {
                    released * ((finish - begin) / (s - begin)).min(1.)
                } else {
                    released * remaining
                };
                let shear = span.abs() * (4.1 - 2.5 * resistance);
                roll + ((contact - released) * remaining).min(shear)
            };
            let lowered = (h - bite).max(bed).max(edge);
            if lowered >= h {
                continue;
            }
            self.ground.cells[k][0] = lowered;
            self.ground.prints[k] = 0.;
            let index = (((z + HALF) / BAND) as usize).min(BANDS - 1);
            flows[usize::from(reverse)][index] += (h - lowered) * VOLUME;
        }

        // Redistribute only after all cells were sampled. A heap deposited on
        // the positive side must not be re-cut by another lane in this tick.
        let axis = b.xz().normalize_or_zero();
        for (way, bands) in flows.iter().enumerate() {
            let reverse = way != 0;
            let forward = -axis.perp() * if reverse { -1. } else { 1. };
            for (i, &volume) in bands.iter().enumerate() {
                if volume <= 0. {
                    continue;
                }
                let z = (i as f32 + 0.5) * BAND - HALF;
                let lip = end + b * z;
                let movement = (delta + twist * z).xz();
                let speed = (movement.dot(forward) / dt).clamp(0., 4.);
                let oblique = -movement.normalize_or_zero().dot(axis);
                let drift = (0.84 * oblique - 1.3 * b.y).clamp(-0.88, 0.88);
                if reverse {
                    let spread = STEP * 1.52;
                    let limit = HALF - spread / b.xz().length();
                    let rear = (z + drift * STEP).clamp(-limit, limit);
                    self.ground.deposit(
                        (end + b * rear).xz() + forward * STEP * 1.65,
                        volume,
                        spread,
                    );
                    continue;
                }

                // Feed the toe against the blade. Only the surface layer
                // breaks into rolling clods. No instantaneous centre-to-tip
                // transport, and the footprint stays ahead of the blade.
                let head = self.ground.height(lip.xz() + forward * (STEP * 0.5)) - lip.y;
                let fill = (head / FACE).clamp(0., 1.);
                let shoulder = z / HALF;
                let shift = drift + shoulder * (0.31 + 1.08 * fill);
                let seed = hash(i as i32, (self.elapsed * 60.).round() as i32);
                let moving = if volume > 0.00045 && self.grains.len() < 480 && seed < 0.83 {
                    (volume * (0.49 + 0.19 * fill + 0.18 * seed)).min(0.009)
                } else {
                    0.
                };
                self.feed_edge(lip.xz(), forward, axis, shift, volume - moving);
                if moving > 0. {
                    let start = lip.xz() + forward * (0.08 + 0.06 * seed) + axis * shift * 0.045;
                    let radius = (moving * 0.23873).cbrt();
                    let y = self.ground.height(start).max(lip.y) + radius * 0.6;
                    let roll = speed.sqrt() * (0.38 + 0.72 * fill + 0.46 * seed);
                    let velocity = forward * (speed + roll) + axis * shift * (roll + 0.42 * speed);
                    self.grains.push(Grain {
                        p: vec3(start.x, y, start.y),
                        v: vec3(velocity.x, roll * (0.35 + 0.56 * seed), velocity.y),
                        volume: moving,
                        seed,
                        origin: Origin::Blade,
                        contacts: 0,
                    });
                }
            }
        }
        (force / swept.max(1e-6)).clamp(0., 1.)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::N;
    use glam::vec2;
    fn flat(center: Vec2) -> Game {
        let mut g = Game::new();
        g.ground.follow(center);
        g.ground.cells.fill([0., -0.8]);
        g.ground.original.fill(0.);
        g.ground.native_surface.fill(0.);
        g
    }
    fn frame(p: Vec2, y: f32) -> Mat4 {
        Mat4::from_translation(vec3(p.x, y, p.y))
    }
    fn total(g: &Game) -> f64 {
        g.ground.cells.iter().map(|p| p[0] as f64).sum::<f64>() * VOLUME as f64
            + g.grains.iter().map(|p| p.volume as f64).sum::<f64>()
    }
    #[test]
    fn blade_does_not_move_a_disconnected_pile() {
        let mut g = flat(Vec2::ZERO);
        // A bank half a metre away with a flat gap in front. Working
        // material right against the lip must not tow the second bank.
        for (k, v) in g.ground.brush(Vec2::ZERO, 2.) {
            if v.x >= 0.5 && v.y.abs() < 1.2 {
                g.ground.cells[k][0] = 0.92;
            } else if v.x.abs() < 0.14 && v.y.abs() < 0.5 {
                g.ground.cells[k][0] = 0.67;
            }
        }
        let untouched = g.ground.cells.clone();
        let before = total(&g);
        let a = frame(-Vec2::X * 0.025, 0.);
        let b = frame(Vec2::ZERO, 0.);
        assert!(g.grade(a, b, 1. / 60.) > 0.);
        for (k, v) in g.ground.brush(Vec2::ZERO, 2.) {
            if v.x >= 0.5 {
                assert_eq!(g.ground.cells[k], untouched[k], "premature motion at {v}");
            }
        }
        assert!((total(&g) - before).abs() < 0.00001);
    }

    #[test]
    fn cutting_requires_contact_with_the_interpolated_surface() {
        let mut g = flat(Vec2::ZERO);
        for (k, v) in g.ground.brush(Vec2::ZERO, 2.) {
            if v.x >= STEP {
                g.ground.cells[k][0] = 0.2;
            }
        }
        let initial = g.ground.cells.clone();
        let a = frame(Vec2::X * 0.06, 0.16);
        let b = frame(Vec2::X * 0.09, 0.16);
        assert!(g.ground.height(b.w_axis.xz()) < 0.16);
        assert_eq!(g.grade(a, b, 1. / 60.), 0.);
        assert_eq!(g.ground.cells, initial);
        assert!(g.grains.is_empty());
    }

    #[test]
    fn loaded_centre_does_not_teleport_soil_to_the_ends() {
        let mut g = flat(Vec2::ZERO);
        for (k, v) in g.ground.brush(Vec2::ZERO, 0.42) {
            g.ground.cells[k][0] = (1.24 - 3.1 * v.length()).max(0.);
        }
        let before = total(&g);
        g.grade(
            frame(-Vec2::X * 0.02, 0.),
            frame(Vec2::X * 0.02, 0.),
            1. / 60.,
        );
        assert!(!g.grains.is_empty());
        for (k, v) in g.ground.brush(Vec2::ZERO, 3.) {
            if v.y.abs() > 0.95 || v.x > 1.3 {
                assert_eq!(g.ground.cells[k][0], 0., "long jump to {v:?}");
            }
        }
        assert!((total(&g) - before).abs() < 0.00001);
    }

    #[test]
    fn corner_holds_the_whole_footprint_until_it_has_passed_the_cheek() {
        let blade = Face::new(Mat4::IDENTITY);
        for s in [-1., 1.] {
            let mut clod = Grain {
                p: vec3(0., 0.4, s * (HALF + 0.12)),
                v: vec3(-1., 0., -s),
                volume: 0.002,
                seed: 0.5,
                origin: Origin::Blade,
                contacts: 0,
            };
            blade.constrain(&mut clod, 0.08);
            assert!(clod.origin == Origin::Flank);
            clod.p = vec3(-0.2, 0.4, s * HALF);
            blade.constrain(&mut clod, 0.08);
            assert!(clod.v.z.abs() < 1e-6);
            assert!(blade.landing(&clod, 0.24).y * s >= HALF + 0.24);
            clod.p.x = -0.72;
            blade.constrain(&mut clod, 0.08);
            assert!(clod.origin == Origin::Loose);
        }
    }

    #[test]
    fn rolling_clods_clear_the_crest_and_settle_without_losing_volume() {
        let mut g = flat(Vec2::ZERO);
        for (k, v) in g.ground.brush(Vec2::ZERO, 2.4) {
            g.ground.cells[k][0] = (0.82 - 0.64 * v.x.abs() - 0.21 * v.y.abs()).max(0.);
        }
        g.dozer.lift = 0.;
        let before = total(&g);
        let mut crest = false;
        let mut spill = [false; 2];
        let dt = 1. / 60.;
        let mut place = frame(vec2(-1.32, 0.), 0.);
        let mut soil = crate::compute::Soil::new(N, STEP);
        for i in 1..=114 {
            let next = frame(vec2(-1.32 + i as f32 * 0.025, 0.), 0.);
            g.elapsed += dt;
            g.dozer.body = next * Mat4::from_translation(-glam::Vec3::X * 3.96);
            g.grade(place, next, dt);
            g.transit_from(dt, place);
            if i % 2 == 0 {
                g.ground.step(&mut soil, next);
            }
            for p in &g.grains {
                let x = p.p.x - next.w_axis.x;
                if p.p.z.abs() > HALF {
                    spill[usize::from(p.p.z > 0.)] = true;
                }
                if x > 0.62 && p.p.y > 0.35 {
                    crest = true;
                }
                if p.p.z.abs() < HALF - 0.15 && p.p.y < FACE {
                    assert!(
                        x >= -0.001,
                        "step {i} x={x} position={:?} blade={} front={}",
                        p.p,
                        p.origin == Origin::Blade,
                        g.ground.height(next.w_axis.xz() + Vec2::X * STEP)
                    );
                }
            }
            place = next;
        }
        assert!(
            crest && spill == [true, true],
            "crest {crest}, spill {spill:?}"
        );
        for _ in 0..240 {
            g.transit(dt);
        }
        assert!(g.grains.is_empty());
        assert!((before - total(&g)).abs() < 0.0001);
    }

    #[test]
    fn backdrag_does_not_mine_a_flat_lane() {
        let mut g = flat(Vec2::ZERO);
        for _ in 0..15 {
            for j in -30..30 {
                let at = |i: i32| frame(vec2(-i as f32 / 32., 0.), -0.18);
                g.grade(at(j), at(j + 1), 1. / 60.);
            }
        }
        let lowest = g.ground.cells.iter().map(|p| p[0]).fold(0., f32::min);
        assert!(lowest >= -0.012, "backdrag rut {lowest}");
        assert!(total(&g).abs() < 0.0001);
    }
    #[test]
    fn loose_pile_moves_ahead_of_the_blade_instead_of_being_tunnelled_through() {
        let mut g = flat(Vec2::ZERO);
        for (k, v) in g.ground.brush(Vec2::ZERO, 1.3) {
            g.ground.cells[k][0] = (0.96 - 0.84 * v.length()).max(0.);
        }
        let before = total(&g);
        for j in -36..16 {
            let at = |i: i32| frame(vec2(i as f32 / 32., 0.), 0.);
            g.grade(at(j), at(j + 1), 1. / 60.);
        }
        let left = g.ground.height(Vec2::ZERO);
        assert!(left < 0.015, "soil left behind the edge {left}");
        assert!(g.ground.height(Vec2::X * 0.83) > 0.26);
        assert!((total(&g) - before).abs() < 0.0001);
    }
    #[test]
    fn resting_and_lifted_blades_cannot_dig() {
        let mut g = flat(Vec2::ZERO);
        let a = frame(Vec2::ZERO, -0.25);
        let raised = frame(Vec2::ZERO, 0.16);
        assert_eq!(g.grade(a, a, 0.016), 0.);
        assert_eq!(g.grade(a, raised, 0.016), 0.);
        assert_eq!(g.grade(raised, frame(Vec2::X, 0.16), 0.016), 0.);
        assert!(g.ground.cells.iter().all(|c| c[0] == 0.));
        assert!(g.grains.is_empty());
    }
    #[test]
    fn moving_blade_pushes_a_conservative_berm_and_spills_at_edges() {
        let mut g = flat(Vec2::ZERO);
        let rock = (N / 2) * (N + 1);
        g.ground.cells[rock] = [0., 0.];
        let before = total(&g);
        for j in -12..12 {
            let at = |i: i32| frame(vec2(i as f32 / 32., 0.), -0.15);
            let load = g.grade(at(j), at(j + 1), 1. / 60.);
            assert!(load > 0. && load <= 1.);
        }
        assert_eq!(g.ground.cells[rock], [0., 0.]);
        assert!(g.ground.height(vec2(0., 0.5)) < -0.10);
        assert!(g.ground.height(vec2(0.75, 0.5)) > 0.);
        assert!(g
            .ground
            .cells
            .iter()
            .enumerate()
            .any(|(i, c)| { (i / N).abs_diff(N / 2) as f32 * STEP > HALF && c[0] > 0. }));
        assert!(!g.grains.is_empty());
        assert!((total(&g) - before).abs() < 0.00001);
    }
    #[test]
    fn crossfall_survives_translation_and_backdrag_is_shallower() {
        for center in [Vec2::ZERO, vec2(-248., 632.)] {
            let mut g = flat(center);
            let lean = Mat4::from_rotation_x(0.1);
            let a = frame(center - Vec2::X * 0.25, 0.) * lean;
            let b = frame(center + Vec2::X * 0.25, 0.) * lean;
            g.grade(a, b, 0.25);
            let forward = g.ground.height(center + Vec2::Y * 1.25);
            assert!(forward < -0.10);
            assert_eq!(g.ground.height(center - Vec2::Y * 1.25), 0.);
            assert!(total(&g).abs() < 0.00001);
            g.ground.cells.fill([0., -0.8]);
            g.grains.clear();
            g.grade(b, a, 0.25);
            let reverse = g.ground.height(center + Vec2::Y * 1.25);
            assert!(reverse < 0. && reverse > forward);
            assert!(g.ground.height(center - Vec2::X * 0.5 + Vec2::Y * 1.25) > 0.);
            assert!(total(&g).abs() < 0.00001);
        }
    }
}
