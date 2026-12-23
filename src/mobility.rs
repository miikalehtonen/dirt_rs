//! Machine switching and locomotion share world-space collision and the same ground.
use super::{rot, wrap, Game, Input, DRIVE_SPEED};
use crate::{
    dozer, forest,
    machine::{AXLE, TRACK_Z},
    site,
    terrain::{Terrain, TreadMotion},
};
use glam::{vec2, Mat4, Vec2, Vec3Swizzles, Vec4Swizzles};

const BANDS: usize = 21;
const BAND: f32 = dozer::WIDTH / BANDS as f32;
const MAX_PULL: f32 = 145.; // kN at the drawbar

// Speeds in m/s, accelerations in m/s^2, forces in kN.
struct Drive {
    top: f32,
    turn: f32,
    acceleration: f32,
    brake: f32,
    weight: f32,
    pull: f32,
}

fn approach(current: f32, target: f32, step: f32) -> f32 {
    if (target - current).abs() <= step {
        target
    } else {
        current + step.copysign(target - current)
    }
}

fn bearing(ground: &Terrain, pos: Vec2, yaw: f32) -> f32 {
    let dir = rot(yaw);
    let mut support = 0.;
    for s in [-1., 1.] {
        let rail = pos + dir.perp() * (TRACK_Z * s);
        for x in [-0.75, 0., 0.75] {
            support += ground.bearing(rail + dir * (x * AXLE));
        }
    }
    (support / 6.).clamp(0., 1.)
}

#[derive(Default)]
struct Contact {
    draft: f32,
    depth: f32,
    rock: f32,
}

#[derive(Clone)]
pub struct Crawler {
    pub pos: Vec2,
    pub yaw: f32,
    pub travel: f32,
    pub turn_distance: f32,
    pub body: Mat4,
    pub lift: f32,
    pub angle: f32,
    pub tilt: f32,
    pub float: bool,
    resistance: f32,
    draft: f32,
    // Portion of actual lift caused by back-pressure. The physical position
    // remains authoritative on save/load and when the driver takes over.
    relief: f32,
}
impl Crawler {
    pub(super) fn new() -> Self {
        Self {
            pos: vec2(-4.75, 7.2),
            yaw: 0.,
            travel: 0.,
            turn_distance: 0.,
            body: Mat4::IDENTITY,
            lift: 0.46,
            angle: 0.,
            tilt: 0.,
            float: false,
            resistance: 0.,
            draft: 0.,
            relief: 0.,
        }
    }
    // Integrate the footprint instead of balancing the chassis on the
    // tallest sample under each corner. Short ruts should not jerk the
    // blade up and down as individual grousers cross them.
    fn supported_body(&self, ground: &Terrain) -> Mat4 {
        let fwd = rot(self.yaw);
        let side = fwd.perp();
        let mut h = [0.; 2];
        let mut moment = 0.;
        let mut inertia = 0.;
        const HALF_STATIONS: i32 = 12;
        let mut samples = [[0.; (2 * HALF_STATIONS + 1) as usize]; 2];
        for (i, s) in [-1., 1.].into_iter().enumerate() {
            let at = self.pos + side * (s * TRACK_Z);
            for j in -HALF_STATIONS..=HALF_STATIONS {
                let x = j as f32 * AXLE / HALF_STATIONS as f32;
                let p = at + fwd * x;
                let l = ground.height(p - side * 0.215);
                let r = ground.height(p + side * 0.215);
                let c = ground.height(p);
                let z = 0.25 * (l + r + c * 2.);
                samples[i][(j + HALF_STATIONS) as usize] = z;
                h[i] += z;
                moment += z * x;
                inertia += x * x;
            }
            h[i] /= (2 * HALF_STATIONS + 1) as f32;
        }
        let pitch = (moment / inertia).atan().clamp(-0.49, 0.49);
        let roll = ((h[0] - h[1]) / (2. * TRACK_Z)).atan().clamp(-0.49, 0.49);
        let mut high = 0f32;
        let mut support = 0.;
        let slope = pitch.tan();
        for (i, rail) in samples.iter().enumerate() {
            for (j, &height) in rail.iter().enumerate() {
                let x = (j as f32 - HALF_STATIONS as f32) * AXLE / HALF_STATIONS as f32;
                let diff = (height - h[i] - x * slope).max(0.);
                high = high.max(diff);
                support += diff * diff;
            }
        }
        let elevation =
            0.5 * (h[0] + h[1]) + 0.24 * high + (support / (4 * HALF_STATIONS + 2) as f32).sqrt();
        Mat4::from_translation(glam::vec3(self.pos.x, elevation, self.pos.y))
            * Mat4::from_rotation_y(self.yaw)
            * Mat4::from_rotation_z(pitch)
            * Mat4::from_rotation_x(roll)
    }

    // No pressure across an air gap. A bank or a parcel can contribute
    // only in the bands where the cutting edge itself is touching soil.
    fn contact(&self, ground: &Terrain, grains: &[crate::earth::Grain], reverse: bool) -> Contact {
        let blade = self.blade();
        let axis = blade.z_axis.xz().normalize();
        let normal = -axis.perp();
        let mut result = Contact::default();
        let mut engaged = [false; BANDS];
        for (i, touching) in engaged.iter_mut().enumerate() {
            let z = (i as f32 + 0.5) * BAND - dozer::WIDTH * 0.5;
            let lip = blade.w_axis + blade.z_axis * z;
            let toe = ground.height(lip.xz()) - lip.y;
            if toe <= 0. {
                continue;
            }
            *touching = true;
            let offset = if reverse { -0.03 } else { 0.03 };
            let face = (ground.height(lip.xz() + normal * offset) - lip.y).max(0.);
            let depth = 0.5 * (toe + face);
            if i > 0 && i + 1 < BANDS {
                result.depth = result.depth.max(depth);
            }
            if reverse {
                // A buried heel slows withdrawal but must never trap the crawler.
                result.draft += BAND * 33. * depth;
                continue;
            }
            let bed = ground.bedrock_near(lip.xz());
            result.rock = result
                .rock
                .max(crate::terrain::smooth(0., 0.07, bed - lip.y));
            let strength = ground.resistance(lip.xz());
            // Soil shear pressure in kPa integrated over the cut area.
            result.draft += BAND * depth * (23. + 78. * strength + 18. * depth);
            // Integrate the wedge on the face separately from the cut.
            // Stop at a gap so a detached pile cannot brake the tracks.
            for j in 0..4 {
                let x = 0.15 + j as f32 * 0.30;
                let head = ground.height(lip.xz() + normal * x) - lip.y;
                if head <= 0. {
                    break;
                }
                result.draft += 16. * BAND * 0.30 * head.min(dozer::FACE);
            }
        }
        if !reverse && engaged.iter().any(|&v| v) {
            for grain in grains {
                let r = grain.p - blade.w_axis.truncate();
                let x = r.xz().dot(normal);
                let z = r.xz().dot(axis) / blade.z_axis.xz().length();
                let y = r.y - z * blade.z_axis.y;
                if !(0.0..1.2).contains(&x) || !(0.0..dozer::FACE).contains(&y) {
                    continue;
                }
                if z.abs() < dozer::WIDTH * 0.5 {
                    let i = ((z + dozer::WIDTH * 0.5) / BAND) as usize;
                    if engaged[i.min(BANDS - 1)] {
                        result.draft += 16. * grain.volume;
                    }
                }
            }
        }
        result
    }

    fn relieve(&mut self, ground: &Terrain, travel: f32, dt: f32) {
        if travel == 0. {
            return;
        }
        let reversing = travel < 0.;
        let allowed = if reversing {
            0.035
        } else {
            dozer::FACE * self.blade().y_axis.y * 0.82
        };
        let pressure = self.contact(ground, &[], reversing).depth - allowed;
        // Travel-limited return avoids plunging back into the same ridge
        // on a change of direction. Lift is rate-limited by the cylinders.
        let release = self.relief.min(0.39 * travel.abs()).min(1.15 * dt);
        let rise = if reversing { 1.65 } else { 0.92 };
        let adjustment = (pressure / self.body.y_axis.y).clamp(-release, rise * dt);
        let actual = (self.lift + adjustment).clamp(-0.5, 1.45);
        self.relief = (self.relief + (actual - self.lift)).max(0.);
        self.lift = actual;
    }

    pub fn draft_kn(&self) -> f32 {
        self.draft
    }
    pub fn blade(&self) -> Mat4 {
        self.body * dozer::blade(self.lift, self.tilt, self.angle)
    }
}
impl Game {
    // The hydraulic motors regulate belt speed. The chassis can only
    // follow as far as the grousers can transmit shear into the ground.
    // Keep both velocities signed so a reversal brakes all the way to
    // rest before the drive starts pulling in the opposite direction.
    fn propel(&mut self, k: Input, drive: Drive, load: f32, firm: f32, dt: f32) {
        let reversing = self.speed * k.drive < 0. || self.track_speed * k.drive < 0.;
        let throttle = if reversing { 0. } else { k.drive };
        let soft = 1. - firm;
        let pressure = (load / (drive.pull * (1. - 0.25 * soft))).clamp(0., 1.);
        let steering = k.turn * drive.turn;
        let turn_rate = if self.track_turn * steering < 0. || k.turn == 0. {
            2.45
        } else {
            1.55
        };
        self.track_turn = approach(self.track_turn, steering, dt * turn_rate);
        let turn_grip = (0.95 - 0.20 * soft) * (1. - 0.6 * pressure);
        self.yaw_rate = approach(self.yaw_rate, self.track_turn * turn_grip, 1.8 * dt);

        // Reserve motor flow for the outside track. Under high pressure
        // the transmission shifts down, retaining torque at low speed.
        let top = drive.top - TRACK_Z * self.track_turn.abs();
        let belt_target = throttle * top / (1. + 1.65 * pressure + 0.8 * pressure * pressure);
        let accelerating = belt_target.abs() > self.track_speed.abs();
        let motor_rate = if accelerating {
            drive.acceleration
        } else {
            drive.brake + 2. * pressure
        };
        self.track_speed = approach(self.track_speed, belt_target, dt * motor_rate);

        // Light slip on loose fill, rapid breakaway near the traction
        // limit. At full slip the belts keep circulating under load.
        let slip =
            (0.008 + 0.06 * soft + 0.25 * pressure.powi(2) + 0.75 * pressure.powi(5)).min(1.);
        let target = if throttle == 0. {
            0.
        } else {
            self.track_speed * (1. - slip)
        };
        let rate = if self.speed.abs() < target.abs() {
            drive.acceleration * (1. - 0.23 * soft) * (1. - 0.67 * pressure)
        } else {
            drive.brake + 3. * pressure
        };
        self.speed = approach(self.speed, target, rate * dt);
    }

    pub(super) fn drive_excavator(&mut self, k: Input, drag: f32, dt: f32) {
        let firm = bearing(&self.ground, self.pos, self.yaw);
        let drive = Drive {
            top: DRIVE_SPEED,
            turn: 0.66,
            acceleration: 0.73,
            brake: 1.65,
            weight: (23. + 1.7 * self.load()) * 9.81,
            pull: 166.,
        };
        let grade = drive.weight * self.body.x_axis.y * k.drive.signum();
        let load = 124. * drag + 7. * self.load() + grade;
        self.propel(k, drive, load, firm, dt);
    }

    fn drive_dozer(&mut self, k: Input, dt: f32) {
        let d = &mut self.dozer;
        let reverse = self.speed < 0. || (self.speed == 0. && k.drive < 0.);
        let contact = d.contact(&self.ground, &self.grains, reverse);
        let firm = bearing(&self.ground, d.pos, d.yaw);
        let drive = Drive {
            top: if reverse { 3.15 } else { 2.98 },
            turn: 0.83,
            acceleration: 1.12,
            brake: 2.15,
            weight: 20. * 9.81,
            pull: MAX_PULL,
        };
        let force = if k.drive == 0. && self.speed == 0. {
            0.
        } else if reverse {
            contact
                .draft
                .max(MAX_PULL * contact.depth)
                .min(MAX_PULL * 0.68)
        } else {
            contact.draft.max(MAX_PULL * contact.rock)
        };
        if force == 0. || self.speed == 0. {
            d.draft = force;
        } else {
            d.draft += (force - d.draft) * (dt * 9.).min(1.);
        }
        let grade = drive.weight * d.body.x_axis.y;
        let load = if reverse {
            // Reserve enough traction to back the heel out of the cut.
            (d.draft - grade).min(MAX_PULL * 0.64)
        } else {
            d.draft + grade
        };
        self.propel(k, drive, load, firm, dt);
        if self.speed > 0. {
            self.speed *= 1. - contact.rock;
        }
    }

    pub fn focus(&self) -> Vec2 {
        self.walker.unwrap_or(if self.dozer_active {
            self.dozer.pos
        } else {
            self.pos
        })
    }
    pub fn start() -> Self {
        let mut g = Self::new();
        g.walker = Some(vec2(5.4, -5.7));
        g.look = 2.06;
        g.ground.follow(g.focus());
        g
    }
    pub fn align(&mut self) {
        self.body = Self::support(&self.ground, self.pos, self.yaw);
        self.dozer.body = self.dozer.supported_body(&self.ground);
    }
    fn on_foot_blocked(&self, p: Vec2) -> bool {
        let body = |pos: Vec2, yaw: f32| {
            let d = p - pos;
            let dir = rot(yaw);
            d.dot(dir).abs() < 2.3 && d.dot(dir.perp()).abs() < 1.77
        };
        let blade = self.dozer.blade();
        let delta = p - blade.w_axis.xz();
        body(self.pos, self.yaw)
            || body(self.dozer.pos, self.dozer.yaw)
            || (delta.dot(blade.x_axis.xz()).abs() < 0.57
                && delta.dot(blade.z_axis.xz()).abs() < dozer::WIDTH * 0.5 + 0.25)
            || site::blocked(p, 0.28)
            || forest::standing(&self.ground, p, 0.28)
    }
    pub(super) fn board(&mut self) {
        if let Some(p) = self.walker {
            let a = p.distance(self.pos);
            let b = p.distance(self.dozer.pos);
            if a.min(b) > 4.4 {
                self.info("Siirry lähemmäs ohjaamoa");
                return;
            }
            self.dozer_active = b < a;
            self.walker = None;
        } else {
            let p = self.focus();
            let yaw = if self.dozer_active {
                self.dozer.yaw
            } else {
                self.yaw
            };
            let Some(exit) = [
                -std::f32::consts::FRAC_PI_2,
                std::f32::consts::FRAC_PI_2,
                std::f32::consts::PI,
                -2.36,
                2.36,
            ]
            .into_iter()
            .map(|angle| p + rot(yaw - angle) * 2.97)
            .find(|&q| {
                !self.on_foot_blocked(q)
                    && (self.ground.height(q) - self.ground.height(p)).abs() < 2.3
            }) else {
                self.info("Uloskäynti tukossa. Siirrä konetta.");
                return;
            };
            self.look = (p.y - exit.y).atan2(p.x - exit.x);
            self.walker = Some(exit);
            self.dozer_active = false;
        }
        self.notice = 0.;
        self.speed = 0.;
        self.track_speed = 0.;
        self.track_turn = 0.;
        self.yaw_rate = 0.;
        self.dozer.draft = 0.;

        self.ground.follow(self.focus());
        self.align();
    }
    pub(super) fn walk(&mut self, mut pos: Vec2, k: Input, dt: f32) {
        self.look = wrap(self.look + k.swing * dt * 1.95);
        let dir = rot(-self.look);
        let step = (k.drive * dir + k.turn * dir.perp()).clamp_length_max(1.)
            * dt
            * if k.sprint { 5.4 } else { 2.35 };
        for delta in [Vec2::X * step.x, Vec2::Y * step.y] {
            if delta == Vec2::ZERO {
                continue;
            }
            let next = pos + delta;
            let slope = self.ground.height(next) - self.ground.height(pos);
            if !self.on_foot_blocked(next) && slope.abs() < 0.035 + 1.15 * delta.length() {
                pos = next;
            }
        }
        self.walker = Some(pos);
        self.ground.follow(pos);
    }
    pub(super) fn push_blade(&mut self, k: Input, dt: f32) {
        let blade = self.dozer.blade();
        self.drive_dozer(k, dt);
        let d = &mut self.dozer;
        if k.float {
            d.float = !d.float;
        }
        if k.lift != 0. {
            d.float = false;
        }
        if k.lift != 0. || k.float || d.float {
            d.relief = 0.;
        }
        let front = rot(d.yaw);
        let slope =
            (self.ground.height(d.pos + front * self.speed.signum()) - d.body.w_axis.y).max(0.);
        let delta = front * self.speed * dt;
        let next = d.pos + delta;
        if slope < 0.86
            && next.distance(self.pos) > 3.95
            && !site::blocked(next, 1.65)
            && (self.speed <= 0. || (blade.w_axis.xz() + delta).distance(self.pos) > 2.43)
        {
            d.pos = next;
            self.ground.follow(d.pos);
        } else {
            self.speed = 0.;
        }
        d.travel += self.track_speed * dt;
        d.turn_distance += self.track_turn * dt;
        let turn = self.yaw_rate * dt;
        d.yaw = wrap(d.yaw + turn);
        d.body = d.supported_body(&self.ground);
        let rate = dt / (1. + 0.34 * d.resistance);
        d.lift = (d.lift + 1.15 * k.lift * rate).clamp(-0.5, 1.45);
        d.tilt = (d.tilt + k.tilt * 0.39 * rate).clamp(-0.24, 0.24);
        d.angle = (d.angle + k.swing * 0.62 * rate).clamp(-0.5, 0.5);
        if k.level_bucket {
            d.tilt -= d.tilt.clamp(-rate, rate);
            d.angle -= d.angle.clamp(-rate, rate);
        }
        if d.float {
            let p = d.blade().w_axis;
            let error = self.ground.height(p.xz()) - p.y - 0.013;
            d.lift = (d.lift + error.clamp(-1.9 * dt, 1.9 * dt)).clamp(-0.5, 1.45);
        }
        if !d.float && k.lift == 0. {
            d.relieve(&self.ground, self.speed * dt, dt);
        }
        self.ground.crawl(
            d.pos,
            rot(d.yaw),
            d.travel,
            TreadMotion {
                ground_speed: self.speed,
                belt_speed: self.track_speed,
                turn_speed: self.track_turn,
                yaw_rate: self.yaw_rate,
                dt,
                dozer: true,
            },
        );
        let end = d.blade();
        if self.speed != 0. || turn != 0. || k.swing != 0. {
            forest::push_logs(&mut self.ground, blade, end);
            // Strike with the actual cutting edge or crawler hull. A
            // turning blade can sweep a sapling even at zero track speed.
            let mut impact = forest::strike(
                &mut self.ground,
                d.pos,
                1.65,
                front * self.speed.signum(),
                self.speed.abs(),
            );
            impact |= forest::strike_blade(&mut self.ground, blade, end, d.pos, dt);
            if impact {
                self.speed *= 0.24;
                self.gravel = 1.;
            }
        }
        if k.lift != 0. || k.tilt != 0. || k.swing != 0. || k.level_bucket {
            self.hydraulic = 1.;
        }
        // Hydraulics stay loaded even if the tracks stall at the bank.
        self.hydraulic = self.hydraulic.max(0.82 * (d.draft_kn() / MAX_PULL).min(1.));
        let load = self.grade(blade, end, dt);
        self.dozer.resistance += (load - self.dozer.resistance) * (dt * 9.).min(1.);
        self.gravel = self.gravel.max(load);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        compute::Soil,
        terrain::{N, STEP},
    };
    #[test]
    fn continuous_drive_and_dig_beyond_the_starting_patch() {
        let mut g = Game::new();
        let mut cl = Soil::new(N, STEP);
        let dt = 1. / 60.;
        // The centre of this service road bends gently. Follow it using real
        // controls so an old spawn-point clamp or a stale brush cannot pass.
        let mut steps = 0;
        for i in 0..3000 {
            let x = g.pos.x;
            let path = |x: f32| -4. - (x * 0.039).sin() * 4.1 - (x * 0.014).sin() * 9.;
            let steering = (g.pos.y - path(x + 5.)).atan2(5.);
            let k = Input {
                drive: 1.,
                turn: ((steering - g.yaw) * 3.).clamp(-1., 1.),
                lift: if i < 36 { 1. } else { 0. },
                ..Default::default()
            };
            g.step(k, dt, &mut cl);
            steps += 1;
            if g.pos.x >= 45. {
                break;
            }
        }
        println!(
            "Road test {:.2} m from start after {steps} steps, grid centre {:?}",
            g.pos.length(),
            g.ground.origin
        );
        assert!(g.pos.x > 44. && g.ground.origin.x >= 40.);
        for _ in 0..130 {
            g.step(Input::default(), dt, &mut cl);
        }
        let start = g.tip().xz();
        let h = g.ground.height(start);
        for i in 0..174 {
            let mut k = Input::default();
            if i < 98 {
                k.lift = -1.;
            } else if i < 140 {
                k.reach = -1.;
                k.curl = -1.;
            } else {
                k.lift = 1.;
            }
            g.step(k, dt, &mut cl);
        }
        let changed = g.ground.height(start);
        println!(
            "Distant cut at {start:?}, height {h:.3} -> {changed:.3}, load {:.4} m3",
            g.load()
        );
        assert!(g.load() > 0.008 && changed < h - 0.01);
        let here = g.focus();
        g.ground.follow(Vec2::ZERO);
        assert_eq!(g.ground.height(start), changed);
        g.ground.follow(here);
        assert_eq!(g.ground.height(start), changed);
    }

    #[test]
    fn a_gap_under_the_toe_is_not_contact() {
        let mut g = Game::new();
        g.ground.cells.fill([0., -2.]);
        g.dozer.lift = 0.01;
        g.align();
        let d = &mut g.dozer;
        let lip = d.blade().w_axis.xz();
        for (k, r) in g.ground.brush(lip, 2.) {
            if r.x.abs() > STEP {
                g.ground.cells[k][0] = 1.5;
            }
        }
        for reverse in [false, true] {
            let contact = d.contact(&g.ground, &[], reverse);
            assert_eq!(contact.depth, 0.);
            assert_eq!(contact.draft, 0.);
            d.relieve(&g.ground, if reverse { -0.02 } else { 0.02 }, 1. / 60.);
            assert_eq!(d.lift, 0.01);
        }
    }

    #[test]
    fn rolling_bank_slows_drive_and_a_deep_cut_stalls() {
        let mut g = Game::new();
        g.ground.cells.fill([0., -2.]);
        g.dozer.lift = -0.08;
        g.align();
        let d = &mut g.dozer;
        let lip = d.blade().w_axis.xz();
        let light = d.contact(&g.ground, &[], false);
        for (k, r) in g.ground.brush(lip, 2.5) {
            if r.x > STEP {
                g.ground.cells[k][0] = 0.7;
            }
        }
        let loaded = d.contact(&g.ground, &[], false);
        assert!(loaded.draft > light.draft + 35.);
        let dt = 1. / 60.;
        let k = Input {
            drive: 1.,
            ..Default::default()
        };
        g.speed = 2.98;
        g.track_speed = 2.98;
        for _ in 0..180 {
            let previous = g.speed;
            g.drive_dozer(k, dt);
            assert!((g.speed - previous).abs() <= 5.16 * dt);
        }
        assert!((0.2..1.9).contains(&g.speed));
        assert!(g.track_speed > g.speed);
        for (k, _) in g.ground.brush(lip, 2.5) {
            g.ground.cells[k][0] = 1.;
        }
        for _ in 0..180 {
            g.drive_dozer(k, dt);
        }
        assert_eq!(g.speed, 0.);
        assert!(g.track_speed > 0.5);
        for _ in 0..90 {
            g.drive_dozer(Input { drive: -1., ..k }, dt);
        }
        assert!(g.speed < 0.);
    }

    #[test]
    fn both_machines_brake_before_reversing() {
        let dt = 1. / 60.;
        for dozer in [false, true] {
            let mut g = Game::new();
            g.ground.cells.fill([0., -2.]);
            g.align();
            let step = |g: &mut Game, drive: f32| {
                let k = Input {
                    drive,
                    ..Default::default()
                };
                if dozer {
                    g.drive_dozer(k, dt);
                } else {
                    g.drive_excavator(k, 0., dt);
                }
            };
            for _ in 0..60 {
                step(&mut g, 1.);
            }
            assert!(g.speed > 0.4 && g.speed <= if dozer { 1.13 } else { 0.74 });
            let mut stopped = false;
            for _ in 0..120 {
                let old = g.speed;
                step(&mut g, -1.);
                assert!((g.speed - old).abs() < 2.2 * dt);
                stopped |= g.speed == 0. && g.track_speed == 0.;
                if g.speed < 0. {
                    assert!(stopped && g.track_speed < 0.);
                    break;
                }
            }
            assert!(g.speed < 0.);
            for _ in 0..10 {
                step(&mut g, 0.);
            }
            assert_eq!((g.speed, g.track_speed), (0., 0.));
        }
    }

    #[test]
    fn excavator_loses_traction_on_loose_fill_and_steers_progressively() {
        let dt = 1. / 60.;
        let mut soft = Game::new();
        soft.ground.cells.fill([0., -2.]);
        soft.ground.native_surface.fill(-0.4);
        soft.align();
        let mut hard = soft.clone();
        hard.ground.cells.fill([0., 0.]);
        let k = Input {
            drive: 1.,
            ..Default::default()
        };
        for _ in 0..180 {
            soft.drive_excavator(k, 0.65, dt);
            hard.drive_excavator(k, 0.65, dt);
        }
        assert!(soft.speed < hard.speed);
        assert!(soft.speed / soft.track_speed < hard.speed / hard.track_speed);
        for _ in 0..120 {
            soft.drive_excavator(k, 1.5, dt);
        }
        assert_eq!(soft.speed, 0.);
        assert!(soft.track_speed > 0.3);
        let turn = Input {
            turn: 1.,
            ..Default::default()
        };
        soft.drive_excavator(turn, 0., dt);
        assert!(soft.yaw_rate > 0. && soft.yaw_rate < 0.05);
        for _ in 0..90 {
            soft.drive_excavator(turn, 0., dt);
        }
        assert_eq!(soft.speed, 0.);
        assert!(soft.track_turn > soft.yaw_rate && soft.yaw_rate > 0.35);
    }

    #[test]
    fn back_pressure_yields_and_releases_with_travel() {
        let mut g = Game::new();
        g.ground.cells.fill([0., -1.]);
        g.dozer.lift = -0.32;
        g.align();
        let dt = 1. / 60.;
        let d = &mut g.dozer;
        for _ in 0..24 {
            let old = d.lift;
            d.relieve(&g.ground, -0.015, dt);
            assert!((d.lift - old).abs() <= 1.65 * dt + 1e-6);
        }
        assert!(d.contact(&g.ground, &[], true).depth < 0.04);
        let supported = d.lift;
        d.relieve(&g.ground, 0., dt);
        assert_eq!(d.lift, supported);
        for _ in 0..80 {
            d.relieve(&g.ground, 0.02, dt);
        }
        assert!((d.lift + 0.32).abs() < 1e-5);
        assert!(d.relief < 1e-5);
    }

    #[test]
    fn loaded_face_yields_without_overriding_driver_lift_or_float() {
        let mut g = Game::new();
        g.ground.cells.fill([0., -1.]);
        g.dozer.lift = 0.;
        g.align();
        let dt = 1. / 60.;
        let centre = g.dozer.blade().w_axis.xz() + Vec2::X * 0.20;
        for (k, _) in g.ground.brush(centre, 0.4) {
            g.ground.cells[k][0] = dozer::FACE;
        }
        g.dozer.relieve(&g.ground, 0.02, dt);
        let raised = g.dozer.lift;
        assert!(raised > 0. && raised <= 0.92 * dt);
        g.push_blade(
            Input {
                lift: -1.,
                ..Default::default()
            },
            dt,
        );
        assert!(g.dozer.lift < raised);
        assert_eq!(g.dozer.relief, 0.);
        g.push_blade(
            Input {
                float: true,
                ..Default::default()
            },
            dt,
        );
        assert!(g.dozer.float && g.dozer.relief == 0.);
    }

    #[test]
    fn embedded_edge_stops_on_rock_and_can_be_withdrawn() {
        let mut g = Game::new();
        g.ground.cells.fill([0., 0.]);
        g.dozer.lift = -0.16;
        g.align();
        let start = g.dozer.pos;
        for drive in [1.; 16] {
            g.push_blade(
                Input {
                    drive,
                    ..Default::default()
                },
                1. / 60.,
            );
        }
        assert_eq!(g.dozer.pos, start);
        assert!(g.dozer.travel > 0. && g.track_speed > 0.);
        for _ in 0..60 {
            g.push_blade(
                Input {
                    drive: -1.,
                    ..Default::default()
                },
                1. / 60.,
            );
        }
        assert!(g.dozer.pos.x < start.x);
    }

    #[test]
    fn cliff_is_blocked_in_both_directions() {
        let mut g = Game::new();
        let edge = vec2(6., -4.);
        let pit = edge + Vec2::X * STEP;
        let row = N / 2 - 32;
        let col = N / 2 + 48;
        g.ground.cells[row * N + col + 1][0] = g.ground.height(edge) - 1.;
        g.look = 0.;
        for (start, drive) in [(edge, 1.), (pit, -1.)] {
            g.walk(
                start,
                Input {
                    drive,
                    ..Default::default()
                },
                1. / 60.,
            );
            assert_eq!(g.walker, Some(start));
        }
    }

    #[test]
    fn switching_vehicles_requires_walking_to_them() {
        let mut g = Game::start();
        let pos = g.focus();
        g.board();
        assert_eq!(g.walker, Some(pos));
        let walk_to = |g: &mut Game, to: Vec2| {
            for _ in 0..300 {
                let p = g.walker.unwrap();
                if p.distance(to) < 0.1 {
                    break;
                }
                let d = to - p;
                g.look = d.y.atan2(d.x);
                g.walk(
                    p,
                    Input {
                        drive: 1.,
                        sprint: true,
                        ..Default::default()
                    },
                    1. / 60.,
                );
            }
            assert!(g.focus().distance(to) < 0.15, "{:?} -> {:?}", g.focus(), to);
        };
        walk_to(&mut g, vec2(0., -3.));
        g.board();
        assert!(g.walker.is_none() && !g.dozer_active);
        g.board();
        walk_to(&mut g, vec2(-4.75, -3.));
        walk_to(&mut g, vec2(-4.75, 4.35));
        g.board();
        assert!(g.walker.is_none() && g.dozer_active);
        let at = g.pos;
        for i in 0..200 {
            if i == 96 {
                assert!((-3.9..-3.1).contains(&g.dozer.pos.x));
                assert!(g.speed < 1.85);
            }
            g.push_blade(
                Input {
                    drive: 1.,
                    ..Default::default()
                },
                1. / 60.,
            );
        }
        assert!(g.dozer.pos.x > -1.5 && g.pos == at);
        g.board();
        assert!(g.walker.is_some() && !g.dozer_active);
        assert_eq!(
            (g.speed, g.track_speed, g.track_turn, g.yaw_rate),
            (0., 0., 0., 0.)
        );
    }
}
