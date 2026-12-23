use crate::{
    compute::Soil,
    machine::{self, Pose},
    terrain::{hash, Terrain},
};
use glam::{vec2, vec3, Mat4, Vec2, Vec3, Vec3Swizzles};
use std::f32::consts::{PI, TAU};

#[path = "mobility.rs"]
mod mobility;
use mobility::Crawler;
pub const DRIVE_SPEED: f32 = 1.55;
pub const REACH: [f32; 2] = [3.55, 7.7];
pub const LIFT: [f32; 2] = [-1.7, 4.2];
pub const CAP: f32 = 1.1;
#[derive(Default, Clone, Copy)]
pub struct Input {
    pub drive: f32,
    pub turn: f32,
    pub swing: f32,
    pub reach: f32,
    pub lift: f32,
    pub curl: f32,
    pub tilt: f32,
    pub level_bucket: bool,
    pub enter: bool,
    pub sprint: bool,
    pub float: bool,
    pub blast: bool,
}
#[derive(Clone)]
pub struct Particle {
    pub p: Vec3,
    pub v: Vec3,
    pub size: f32,
    pub time: f32,
    pub dust: bool,
    pub seed: f32,
}
#[derive(Clone)]
pub struct Game {
    pub grains: Vec<crate::earth::Grain>,
    pub ground: Terrain,
    pub pos: Vec2,
    pub yaw: f32,
    pub slew: f32,
    pub travel: f32,
    pub turn_distance: f32,
    pub body: Mat4,
    pub pose: Pose,
    pub tilt: f32,
    pub bucket: crate::earth::Bucket,
    pub walker: Option<Vec2>,
    pub dozer: Crawler,
    pub dozer_active: bool,
    pub look: f32,
    pub parts: Vec<Particle>,
    pub message: &'static str,
    pub notice: f32,
    pub cool: f32,
    pub speed: f32,
    pub hydraulic: f32,
    pub gravel: f32,
    pub detonate: bool,
    pub reach: f32,
    pub lift: f32,
    pub elapsed: f32,
    delay: f32,
    seed: i32,
    pub track_speed: f32,
    pub track_turn: f32,
    pub yaw_rate: f32,
}
fn rot(a: f32) -> Vec2 {
    vec2(a.cos(), -a.sin())
}
fn wrap(a: f32) -> f32 {
    (a + PI).rem_euclid(TAU) - PI
}
pub(crate) fn pose_for(x: f32, y: f32, bucket: f32) -> Pose {
    let base = machine::pivot();
    let w = vec2(x - base.x, y - base.y) - vec2(bucket.cos(), bucket.sin()) * machine::BUCKET;
    let (a, b) = (machine::BOOM, machine::STICK);
    let len = w.length().clamp(a - b + 0.001, a + b - 0.01);
    let boom = w.y.atan2(w.x)
        + ((a * a + len * len - b * b) / (2. * a * len))
            .clamp(-1., 1.)
            .acos();
    let stick = boom
        - ((len * len - a * a - b * b) / (2. * a * b))
            .clamp(-1., 1.)
            .acos();
    Pose {
        boom,
        stick,
        bucket,
    }
}
impl Game {
    pub fn new() -> Self {
        let pose = pose_for(6.42, 1.12, -1.85);
        let mut g = Self {
            ground: Terrain::new(),
            grains: Vec::with_capacity(640),
            pos: Vec2::ZERO,
            yaw: 0.,
            slew: 0.,
            travel: 0.,
            turn_distance: 0.,
            body: Mat4::IDENTITY,
            pose,
            tilt: 0.,
            bucket: crate::earth::Bucket::default(),
            walker: None,
            dozer: Crawler::new(),
            dozer_active: false,
            look: 0.,
            parts: Vec::new(),
            message: "",
            notice: 0.,
            cool: 0.,
            speed: 0.,
            hydraulic: 0.,
            gravel: 0.,
            detonate: false,
            reach: 6.42,
            lift: 1.12,
            elapsed: 0.,
            delay: 0.,
            seed: 0,
            track_speed: 0.,
            track_turn: 0.,
            yaw_rate: 0.,
        };
        g.align();
        g
    }
    fn support(ground: &Terrain, pos: Vec2, yaw: f32) -> Mat4 {
        let dir = rot(yaw);
        let d = dir.perp();
        let h = |i: f32, j: f32| ground.height(pos + dir * i + d * j);
        // A rigid crawler spans local depressions. Fit each rail from
        // seven stations, weighting the highest contacts on each half.
        let support = |side: f32, end: f32| {
            let at = |d: f32| h(end * d, side * machine::TRACK_Z);
            let samples = [at(0.), at(0.52), at(1.05), at(1.56)];
            let high = samples.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            0.53 * high + 0.47 * samples.iter().sum::<f32>() * 0.25
        };
        let [x1, x2, x3, x4] = [
            support(1., 1.),
            support(-1., 1.),
            support(1., -1.),
            support(-1., -1.),
        ];
        let y = 0.25 * (x1 + x2 + x3 + x4);
        let pitch = ((x1 + x2 - x3 - x4) / 4.52).atan().clamp(-0.49, 0.49);
        let roll = ((x2 + x4 - x1 - x3) / (4. * machine::TRACK_Z))
            .atan()
            .clamp(-0.49, 0.49);
        Mat4::from_translation(vec3(pos.x, y, pos.y))
            * Mat4::from_rotation_y(yaw)
            * Mat4::from_rotation_z(pitch)
            * Mat4::from_rotation_x(roll)
    }
    pub fn belt_activity(&self) -> f32 {
        if self.walker.is_some() {
            return 0.;
        }
        let limit = if self.dozer_active { 2.98 } else { DRIVE_SPEED };
        ((self.track_speed.abs() + machine::TRACK_Z * self.track_turn.abs()) / limit).min(1.)
    }
    pub fn head(&self) -> Mat4 {
        self.body * Mat4::from_rotation_y(self.slew)
    }
    pub fn tip(&self) -> Vec3 {
        self.head().transform_point3(machine::tip(self.pose))
    }
    pub fn info(&mut self, s: &'static str) {
        self.message = s;
        self.notice = 2.6;
    }
    pub(crate) fn random(&mut self) -> f32 {
        self.seed = self.seed.wrapping_add(1);
        hash(self.seed, 781)
    }
    pub(crate) fn particles(&mut self, at: Vec3, n: usize, explosive: bool) {
        for i in 0..n {
            let angle = self.random() * TAU;
            let sp = self.random();
            let size = self.random();
            let seed = self.random();
            let dust = i % (if explosive { 9 } else { 5 }) == 0;
            let radius = if explosive {
                self.random() * 1.7
            } else {
                self.random() * 0.49
            };
            let dir = vec3(angle.sin(), 0., angle.cos());
            let mut p = at + dir * radius;
            if explosive {
                p.y += self.random() * 0.6;
            }
            let fly = if explosive { 8.3 } else { 0.95 };
            let v = dir * (sp * fly * 0.68)
                + Vec3::Y
                    * if explosive {
                        fly * (0.44 + seed * 0.92)
                    } else {
                        seed - 0.72
                    };
            let size = if dust {
                if explosive {
                    0.65 + size * 1.35
                } else {
                    0.14 + size * 0.38
                }
            } else {
                (0.026 + size * size * 0.115) * if explosive { 1.7 } else { 0.72 }
            };
            self.parts.push(Particle {
                p,
                v,
                size,
                time: 0.,
                dust,
                seed,
            });
        }
    }
    pub fn step(&mut self, keys: Input, dt: f32, soil: &mut Soil) {
        self.elapsed += dt;
        self.notice -= dt;
        self.cool = (self.cool - dt).max(0.);
        self.hydraulic = (self.hydraulic - 3. * dt).max(0.);
        self.gravel = (self.gravel - 3. * dt).max(0.);
        self.detonate = false;
        crate::forest::advance(&mut self.ground, dt);
        let old = self.lip();
        let previous_blade = self.dozer.blade();
        let operating = self.walker.is_none() && !self.dozer_active && !keys.enter;
        if keys.enter {
            self.board();
        } else if let Some(p) = self.walker {
            self.walk(p, keys, dt);
        } else if self.dozer_active {
            self.push_blade(keys, dt);
        } else {
            let contact =
                (self.ground.height(old.center.xz()) - old.center.y + 0.09).clamp(0., 0.52);
            let strength = self.ground.resistance(old.center.xz());
            let drag = contact * (0.6 + 2.4 * strength);
            let roll = if keys.level_bucket {
                (-self.tilt / dt).clamp(-1., 1.)
            } else {
                keys.tilt
            };
            let axes = keys.reach.abs()
                + keys.lift.abs()
                + keys.curl.abs()
                + keys.swing.abs()
                + roll.abs();
            let pump = 1. / (1. + 0.26 * (axes - 1.).max(0.));
            self.slew = wrap(self.slew + keys.swing * dt * 0.88 * pump / (1. + drag));
            let forward = rot(self.yaw);
            self.drive_excavator(keys, drag, dt);
            let hill = (self.ground.height(self.pos + forward * self.speed.signum())
                - self.body.w_axis.y)
                .max(0.);
            let next = self.pos + forward * self.speed * dt;
            if hill < 0.72
                && next.distance(self.dozer.pos) > 3.95
                && !crate::site::blocked(next, 1.56)
            {
                if self.speed.abs() > 0.
                    && crate::forest::strike(
                        &mut self.ground,
                        next,
                        1.56,
                        forward * self.speed.signum(),
                        self.speed.abs(),
                    )
                {
                    self.speed *= 0.26;
                    self.gravel = 1.;
                }
                self.pos = next;
                self.ground.follow(self.pos);
            } else {
                self.speed = 0.;
            }
            self.travel += self.track_speed * dt;
            self.turn_distance += self.track_turn * dt;
            self.yaw = wrap(self.yaw + self.yaw_rate * dt);
            self.ground.crawl(
                self.pos,
                rot(self.yaw),
                self.travel,
                crate::terrain::TreadMotion {
                    ground_speed: self.speed,
                    belt_speed: self.track_speed,
                    turn_speed: self.track_turn,
                    yaw_rate: self.yaw_rate,
                    dt,
                    dozer: false,
                },
            );
            self.align();
            let manual = keys.lift != 0. || keys.reach != 0. || keys.curl != 0.;
            if roll != 0. {
                let travel = dt * pump / (1. + 0.26 * self.load() + drag);
                let delta = if keys.level_bucket {
                    (-self.tilt).clamp(-travel, travel)
                } else {
                    roll * travel
                };
                self.tilt = (self.tilt + delta).clamp(-0.61, 0.61);
            }
            if keys.swing != 0. || manual || roll != 0. {
                self.hydraulic = 1.;
            }
            if manual {
                let current = machine::tip(self.pose);
                let rate =
                    dt * pump / (1. + 0.26 * self.load() + if keys.lift > 0. { 0. } else { drag });
                // Curl around the bucket pin. Boom and stick controls translate
                // the pin, while the teeth trace an arc even with those valves shut.
                let angle = (self.pose.bucket + keys.curl * rate * 1.52).clamp(-3.12, -0.87);
                let mut rotated = self.pose;
                rotated.bucket = angle;
                let tip = if keys.curl != 0. {
                    machine::tip(rotated)
                } else {
                    current
                };
                self.reach = (tip.x + keys.reach * rate * 2.).clamp(REACH[0], REACH[1]);
                self.lift = (tip.y + keys.lift * rate * 1.65).clamp(LIFT[0], LIFT[1]);
                self.pose = pose_for(self.reach, self.lift, angle);
            }
            if manual
                || roll != 0.
                || keys.swing != 0.
                || self.speed.abs() > 0.001
                || self.yaw_rate.abs() > 0.001
            {
                self.ease_cut();
                self.engage(old, dt);
            }
            if keys.blast && self.cool == 0. {
                let p = self.tip().xz();
                self.break_rock(p);
                self.detonate = true;
                self.cool = 3.0;
            }
        }
        // An open, raised bucket spills even after the operator steps out.
        if self.load() > 0.
            && (self.pose.bucket > -2.57 || self.tilt != 0.)
            && ((operating && keys.curl > 0.)
                || self.tip().y > self.ground.height(self.tip().xz()) + 0.06)
        {
            self.unload(old, dt);
        }
        self.bucket.settle(self.lip().across.y, dt);
        self.transit_from(dt, previous_blade);
        self.delay += dt;
        if self.delay >= 1. / 30. - 0.00001 {
            self.ground.step(soil, self.dozer.blade());
            if self.ground.dirty {
                self.align();
            }
            self.delay = 0.;
        }
        self.parts.retain_mut(|p| {
            p.time += dt;
            if p.dust {
                p.v *= (-2.6 * dt).exp();
                p.v.y += 0.7 * dt;
                p.v.x += 0.65 * dt;
            } else {
                p.v.y -= 9.81 * dt;
            }
            p.p += p.v * dt;
            let floor = self.ground.height(p.p.xz()) + p.size * 0.4;
            if !p.dust && p.p.y < floor {
                p.p.y = floor;
                p.v.y = p.v.y.abs() * 0.31;
                p.v.x *= 0.72;
                p.v.z *= 0.72;
            }
            p.time < if p.dust { 2.1 } else { 3.3 }
        });
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::{N, STEP, VOLUME};
    #[test]
    fn open_bucket_continues_to_discharge_when_driver_leaves() {
        let mut g = Game::new();
        let mut cl = Soil::new(N, STEP);
        g.pose = pose_for(5.8, 2.2, -1.08);
        g.bucket = crate::earth::Bucket::uniform(0.8);
        let dt = 1. / 60.;
        g.step(
            Input {
                enter: true,
                ..Default::default()
            },
            dt,
            &mut cl,
        );
        assert!(g.walker.is_some());
        let leaving_load = g.load();
        assert!(leaving_load > 0. && leaving_load < 0.8);
        for _ in 0..55 {
            g.step(Input::default(), dt, &mut cl);
        }
        assert!(g.load() < 0.00001);
    }
    #[test]
    fn curl_only_keeps_the_wrist_fixed_aloft() {
        let mut g = Game::new();
        let mut cl = Soil::new(N, STEP);
        let before = machine::wrist(g.pose);
        let at = machine::tip(g.pose);
        for _ in 0..20 {
            g.step(
                Input {
                    curl: -1.,
                    ..Input::default()
                },
                1. / 60.,
                &mut cl,
            );
        }
        let wrist = machine::wrist(g.pose);
        assert!(before.distance(wrist) < 0.00005);
        assert!(machine::tip(g.pose).distance(at) > 0.65);
        assert!((machine::tip(g.pose).distance(wrist) - machine::BUCKET).abs() < 0.00001);
    }
    #[test]
    fn manual_cycle() {
        let mut g = Game::new();
        let mut cl = Soil::new(N, STEP);
        let mut apply = |g: &mut Game, k: Input, n| {
            for _ in 0..n {
                g.step(k, 1. / 60., &mut cl);
            }
        };
        apply(
            &mut g,
            Input {
                lift: -1.,
                ..Input::default()
            },
            50,
        );
        apply(
            &mut g,
            Input {
                reach: -1.,
                curl: -1.,
                ..Input::default()
            },
            38,
        );
        println!("Manual load {} tip {:?}", g.load(), g.tip());
        assert!(g.load() > 0.15 && g.load() <= CAP);
        apply(
            &mut g,
            Input {
                lift: 1.,
                ..Input::default()
            },
            100,
        );
        apply(
            &mut g,
            Input {
                swing: 1.,
                ..Input::default()
            },
            76,
        );
        let at = g.tip().xz();
        let before = g.ground.cells.clone();
        let load = g.load();
        assert!(g.grains.is_empty());
        apply(
            &mut g,
            Input {
                curl: 1.,
                ..Input::default()
            },
            154,
        );
        assert_eq!(g.load(), 0.);
        assert!(g.grains.is_empty());
        // The tooth no longer pivots in place. The mound must form further
        // out in the direction in which the wrist opens, within reach of the
        // stream. Integrate the whole footprint, not one height sample.
        let mut moment = Vec2::ZERO;
        let mut landed = 0.;
        let mut local = 0.;
        for (k, (cell, old)) in g.ground.cells.iter().zip(&before).enumerate() {
            let p = vec2(crate::terrain::coord(k % N), crate::terrain::coord(k / N));
            let amount = (cell[0] - old[0]) * VOLUME;
            moment += p * amount;
            landed += amount;
            if p.distance(at) < 3. {
                local += amount;
            }
        }
        let offset = moment / landed - at;
        let axis = at.normalize();
        println!("Manual discharge {landed:.6} m3, inside 3m {local:.6}, offset along {:.3} across {:.3} m",offset.dot(axis),offset.dot(axis.perp()));
        assert!((landed - load).abs() < 0.00002);
        assert!(local > 0.95 * load);
        assert!(offset.dot(axis.perp()).abs() < 0.5);
        assert!((0.05..2.5).contains(&offset.dot(axis)));
        apply(
            &mut g,
            Input {
                blast: true,
                ..Input::default()
            },
            1,
        );
        assert!(g.detonate);
        apply(
            &mut g,
            Input {
                blast: true,
                ..Input::default()
            },
            1,
        );
        assert!(!g.detonate);
    }
}
