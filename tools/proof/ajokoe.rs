#![windows_subsystem = "windows"]
#![allow(dead_code)]
#[path = "../../src/benchmark.rs"]
mod benchmark;
#[path = "../../src/compute.rs"]
mod compute;
#[path = "../../src/details.rs"]
mod details;
#[path = "../../src/dozer.rs"]
mod dozer;
#[path = "../../src/earth.rs"]
mod earth;
#[path = "../../src/forest.rs"]
mod forest;
#[path = "../../src/game.rs"]
mod game;
#[path = "../../src/hud.rs"]
mod hud;
#[path = "../../src/machine.rs"]
mod machine;
#[path = "../../src/mesh.rs"]
mod mesh;
#[path = "../../src/patina.rs"]
mod patina;
#[path = "../../src/render.rs"]
mod render;
#[path = "../../src/site.rs"]
mod site;
#[path = "../../src/surface.rs"]
mod surface;
#[path = "../../src/terrain.rs"]
mod terrain;
#[path = "../../src/window.rs"]
mod window;
use game::{Game, Input};
use glow::HasContext;

use render::{Camera, Renderer};
use std::io::Write;
use window::Window;

// Repeatable, non-saving round trip on a copy of a parked dozer save.
// Place ennen.sav next to the executable. Escape cancels the visible trial.
use glam::{Vec2, Vec4Swizzles};
use std::time::{Duration, Instant};
#[path = "../../src/save.rs"]
mod save;
// Intersection of the actual cutting edge with one of the original
// sampling lines parallel to the travel direction. The test never steers.
#[derive(Clone, Copy)]
struct Lip {
    along: f32,
    y: f32,
    face: f32,
    head: f32,
    inside: bool,
}
impl Lip {
    fn sample(g: &Game, fwd: Vec2, lane: usize) -> Self {
        let b = g.dozer.blade();
        let offset = (lane as f32 - 8.) * 0.22;
        let z = offset / b.z_axis.xz().dot(fwd.perp());
        let edge = b.w_axis + b.z_axis * z;
        let face = dozer::FACE * b.y_axis.y;
        let head = [0.06, 0.12, 0.24]
            .into_iter()
            .map(|q| g.ground.height(edge.xz() + fwd * q) - edge.y)
            .fold(0., f32::max);
        Self {
            along: edge.xz().dot(fwd),
            y: edge.y,
            face,
            head,
            inside: z.abs() <= dozer::WIDTH * 0.5,
        }
    }
}
#[derive(Default)]
struct Counts {
    count: usize,
    over_10cm: usize,
    sum: f64,
    high: f32,
    tick: u32,
    lane: usize,
    point: Vec2,
}
impl Counts {
    fn add(&mut self, h: f32, tick: u32, lane: usize, p: Vec2) {
        self.count += 1;
        self.over_10cm += usize::from(h > 0.10);
        self.sum += h.max(0.) as f64;
        if h > self.high {
            self.high = h;
            self.tick = tick;
            self.lane = lane;
            self.point = p;
        }
    }
}
#[derive(Default)]
struct Diagnostics {
    // All values accumulated here use the same forward-drive filter as
    // max_bury. The last two pairs are measured against the edge when
    // it passed this point, rather than the current, possibly lower lip.
    groups: [Counts; 10],
}
impl Diagnostics {
    fn write(&self, file: &mut impl Write, stage: usize) {
        for (c, name) in self.groups.iter().zip([
            "original",
            "unswept",
            "swept",
            "swept_middle",
            "swept_shoulders",
            "swept_age200ms",
            "cut_age200ms",
            "cut_age200ms_below_crest",
            "cut_age200ms_overtop",
            "cut_age200ms_middle_below_crest",
        ]) {
            if c.count == 0 {
                continue;
            }
            writeln!(file,"{stage} {name} n={} mean_positive_part={:.4} over_10cm={} max={:.4} tick={} time={:.3} lane={} x={:.4} z={:.4}",c.count,c.sum/c.count as f64,c.over_10cm,c.high,c.tick,c.tick as f32/60.,c.lane,c.point.x,c.point.y).unwrap();
        }
    }
}
fn main() {
    let path = std::env::current_exe().unwrap();
    let dir = path.parent().unwrap();
    let mut game = save::decode(&std::fs::read(dir.join("ennen.sav")).unwrap()).unwrap();
    assert!(game.dozer_active && game.walker.is_none());
    let close_up = std::env::args().any(|a| a == "--blade");
    let video = std::env::args().any(|a| a == "--record");
    let visible = !video && !std::env::args().any(|a| a == "--hidden");
    let mut output = std::io::stdout().lock();
    let mut pixels = if video {
        vec![0u8; 1920 * 1080 * 4]
    } else {
        Vec::new()
    };
    let mut trunk_stops = 0usize;
    let mut w = Window::new(!visible);
    let mut soil = compute::Soil::new(terrain::N, terrain::STEP);
    let mut scene = unsafe { Renderer::new(&w, &game) };
    let mut log = std::fs::File::create(dir.join("passes.csv")).unwrap();
    let mut summary = std::fs::File::create(dir.join("summary.txt")).unwrap();
    let mut lanes = std::io::BufWriter::new(std::fs::File::create(dir.join("lanes.csv")).unwrap());
    writeln!(lanes,"pass,tick,time_s,lane,lateral,x,z,change,start_h,now_h,legacy,local_edge,local_excess,swept,age_s,edge_at_cut,residual,overtop_risk,front_head").unwrap();
    let mut track = std::io::BufWriter::new(std::fs::File::create(dir.join("track.csv")).unwrap());
    writeln!(
        track,
        "pass,tick,moving,offset,centre,full,behind_65cm,front,bank_left_m3,bank_right_m3"
    )
    .unwrap();
    let mut metrics = std::fs::File::create(dir.join("diagnostics.txt")).unwrap();
    let origin = game.dozer.pos;
    let fwd = Vec2::from_angle(-game.dozer.yaw);
    let height = |g: &Game, x: f32, y: f32| g.ground.height(origin + fwd * x + fwd.perp() * y);
    let initial = game.clone();
    let start = Instant::now();
    if visible {
        w.show();
    }
    writeln!(
        log,
        "tick,offset,velocity,pitch,edge,front_high,under_edge,air_litres,draft_kn,trees,angle_deg,log_shift_m,belt_mps,slip_mps,body_y_m"
    )
    .unwrap();
    let mut pitch0 = game.dozer.body.x_axis.y.asin().to_degrees();
    let mut worst_jump = 0f32;
    let mut max_bury = 0f32;
    let mut frame = 0u32;
    'passes: for (stage, goal) in [-3.1, 3.8, -3.1, 3.8, -3.1, 0.].into_iter().enumerate() {
        let dir_sign = if stage % 2 == 0 { -1. } else { 1. };
        let stroke_ground = (dir_sign > 0.).then(|| game.ground.clone());
        let mut stats = Diagnostics::default();
        let mut history: Vec<[Lip; 17]> = Vec::with_capacity(301);
        if dir_sign > 0. {
            history.push(std::array::from_fn(|j| Lip::sample(&game, fwd, j)));
        }
        let mut braking = false;
        for i in 0..420 {
            if !w.poll() || w.hit[27] {
                break 'passes;
            }
            if visible {
                w.camera_motion(true);
            }
            let x = (game.dozer.pos - origin).dot(fwd);
            let d = (goal - x) * dir_sign;
            let speed = (game.speed * dir_sign).max(0.);
            let stopping = speed * speed / 4.30 + 0.5 * speed / 60.;
            if d <= stopping || i >= 326 {
                braking = true;
            }
            let throttle = if braking { 0. } else { dir_sign };
            game.step(
                Input {
                    drive: throttle,
                    ..Default::default()
                },
                1. / 60.,
                &mut soil,
            );
            if throttle > 0.
                && game.speed == 0.
                && forest::standing(&game.ground, game.dozer.pos + 0.06 * fwd, 1.65)
            {
                trunk_stops += 1;
            }
            let b = game.dozer.blade();
            let at = b.w_axis.xz();
            let p = game.dozer.body.x_axis.y.asin().to_degrees();
            worst_jump = worst_jump.max((p - pitch0).abs());
            pitch0 = p;
            let peak = (0..17)
                .map(|j| {
                    game.ground
                        .height(at + fwd * 0.24 + fwd.perp() * (j as f32 - 8.) * 0.22)
                        - b.w_axis.y
                })
                .fold(0., f32::max);
            let bury = (0..17)
                .map(|j| {
                    game.ground
                        .height(at - fwd * 0.20 + fwd.perp() * (j as f32 - 8.) * 0.22)
                        - b.w_axis.y
                })
                .fold(0., f32::max);
            if dir_sign > 0. {
                history.push(std::array::from_fn(|j| Lip::sample(&game, fwd, j)));
            }
            if throttle > 0. && game.speed > 0.1 {
                max_bury = max_bury.max(bury);
                // History includes the pre-drive blade and the current frame.
                // A sample 20 cm aft at the start of a push may not have
                // passed through the blade at all on this stroke.
                let start_ground = stroke_ground.as_ref().unwrap();
                for j in 0..17 {
                    let lateral = (j as f32 - 8.) * 0.22;
                    let point = at - fwd * 0.20 + fwd.perp() * lateral;
                    let h = game.ground.height(point);
                    let h0 = start_ground.height(point);
                    let legacy = h - b.w_axis.y;
                    let here = history.last().unwrap()[j];
                    let local = h - here.y;
                    let x = point.dot(fwd);
                    let hit = history.windows(2).enumerate().rev().find(|(_, pair)| {
                        let (a, b) = (pair[0][j], pair[1][j]);
                        a.inside && b.inside && a.along <= x && b.along > x
                    });
                    let middle = lateral.abs() <= 1.32;
                    let groups = &mut stats.groups;
                    groups[0].add(legacy, frame, j, point);
                    let mut age = f32::NAN;
                    let mut edge_at_cut = f32::NAN;
                    let mut over = false;
                    if let Some((index, pair)) = hit {
                        let (a, b) = (pair[0][j], pair[1][j]);
                        let t = (x - a.along) / (b.along - a.along);
                        edge_at_cut = a.y + (b.y - a.y) * t;
                        age = ((history.len() - 1 - index) as f32 - t) / 60.;
                        // Geometric overtopping risk, not a measured flux.
                        over = a.head > a.face || b.head > b.face;
                        groups[2].add(local, frame, j, point);
                        groups[if middle { 3 } else { 4 }].add(local, frame, j, point);
                        if age >= 0.2 {
                            groups[5].add(local, frame, j, point);
                            let residual = h - edge_at_cut;
                            groups[6].add(residual, frame, j, point);
                            groups[if over { 8 } else { 7 }].add(residual, frame, j, point);
                            if middle && !over {
                                groups[9].add(residual, frame, j, point);
                            }
                        }
                    } else {
                        groups[1].add(local, frame, j, point);
                    }
                    writeln!(lanes,"{},{frame},{:.4},{j},{:.3},{:.4},{:.4},{:.4},{h0:.4},{h:.4},{legacy:.4},{:.4},{local:.4},{},{age:.4},{edge_at_cut:.4},{:.4},{},{:.4}",stage+1,frame as f32/60.,lateral,point.x,point.y,h-h0,here.y,u8::from(hit.is_some()),h-edge_at_cut,u8::from(over),here.head).unwrap();
                }
            }
            // Include the pause at the end of each stroke. Measure relative to
            // the tilted edge and separately at 65 cm behind it (clear of steel).
            if dir_sign > 0. {
                let peak_at = |back: f32, span: i32| {
                    (-span..=span)
                        .map(|j| {
                            let edge = b.w_axis + b.z_axis * (j as f32 * 0.22);
                            game.ground.height(edge.xz() - fwd * back) - edge.y
                        })
                        .fold(0., f32::max)
                };
                let bank = |s: f32| {
                    // Net gain in a fixed strip from the blade end out to
                    // 1.5 m beyond it, along the entire test corridor.
                    let mut net = 0.;
                    for ix in 0..=80 {
                        for iy in 0..12 {
                            let a = ix as f32 * terrain::STEP;
                            let z = s * (0.5 * dozer::WIDTH + (iy as f32 + 0.5) * terrain::STEP);
                            net += height(&game, a, z)
                                - stroke_ground
                                    .as_ref()
                                    .unwrap()
                                    .height(origin + fwd * a + fwd.perp() * z);
                        }
                    }
                    net * terrain::VOLUME
                };
                writeln!(
                    track,
                    "{},{frame},{},{x:.4},{:.4},{:.4},{:.4},{peak:.4},{:.5},{:.5}",
                    stage + 1,
                    u8::from(throttle > 0. && game.speed > 0.1),
                    peak_at(0.20, 6),
                    peak_at(0.20, 8),
                    peak_at(0.65, 6),
                    bank(-1.),
                    bank(1.)
                )
                .unwrap();
            }
            let litres = game.grains.iter().map(|g| g.volume * 1000.).sum::<f32>();
            writeln!(
                log,
                "{frame},{x:.4},{:.4},{p:.3},{:.3},{peak:.3},{bury:.3},{litres:.3},{:.2},{},{:.2},{:.3},{:.4},{:.4},{:.4}",
                game.speed,
                b.w_axis.y,
                game.dozer.draft_kn(),
                game.ground.fallen.len(),
                game.ground
                    .fallen
                    .values()
                    .map(|t| t.angle.to_degrees())
                    .fold(0., f32::max),game.ground.fallen.values().map(|t|t.shift.length()).fold(0.,f32::max), game.track_speed,game.track_speed-game.speed,game.dozer.body.w_axis.y
            )
            .unwrap();
            let stop = braking && (game.speed.abs() < 0.035 || i == 419);
            let record = video && frame.is_multiple_of(2);
            if visible || record || stop || frame == 0 || i == 60 {
                let seconds = frame as f32 / 60.;
                let cam = if close_up {
                    Camera {
                        angle: 1.03,
                        elevation: 0.48,
                        distance: 11.6,
                        mode: 1,
                    }
                } else if seconds < 5.3 {
                    Camera {
                        angle: 2.82,
                        elevation: 0.44,
                        distance: 16.7,
                        mode: 0,
                    }
                } else if seconds < 8.45 {
                    Camera {
                        angle: -0.31,
                        elevation: 0.19,
                        distance: 5.45,
                        mode: 4,
                    }
                } else {
                    let orbit = crate::terrain::smooth(9.0, 20.0, seconds);
                    let high = (std::f32::consts::PI * orbit).sin();
                    Camera {
                        angle: 0.41 + orbit * std::f32::consts::TAU,
                        elevation: 0.29 + high * 0.37,
                        distance: 12.9 + high * 5.2,
                        mode: 0,
                    }
                };
                unsafe {
                    scene.draw(&w, &mut game, cam);
                    if record {
                        w.gl.read_pixels(
                            0,
                            0,
                            w.width,
                            w.height,
                            glow::RGBA,
                            glow::UNSIGNED_BYTE,
                            glow::PixelPackData::Slice(Some(&mut pixels)),
                        );
                        assert_eq!(w.gl.get_error(), glow::NO_ERROR);
                        output.write_all(&pixels).unwrap();
                    }
                    if stop || frame == 0 || i == 60 {
                        let suffix = if frame == 0 {
                            "start"
                        } else if stop {
                            "end"
                        } else {
                            "moving"
                        };
                        render::capture(
                            &w,
                            dir.join(format!("{stage}-{suffix}.png")).to_str().unwrap(),
                        );
                    }
                }
                if stop && !visible && !video {
                    unsafe {
                        let close = Camera {
                            angle: -0.32,
                            elevation: 0.28,
                            distance: 4.20,
                            mode: 4,
                        };
                        scene.draw(&w, &mut game, close);
                        render::capture(
                            &w,
                            dir.join(format!("{stage}-track.png")).to_str().unwrap(),
                        );
                        // Photograph the fresh berm at eye level without
                        // moving the operator or advancing the simulation.
                        let mut observer = game.clone();
                        observer.walker = Some(game.dozer.pos + fwd * 6.05 + fwd.perp() * 1.42);
                        observer.look = (-fwd).to_angle();
                        let ground = Camera {
                            angle: 0.,
                            elevation: 0.98,
                            distance: 0.,
                            mode: 0,
                        };
                        scene.draw(&w, &mut observer, ground);
                        render::capture(
                            &w,
                            dir.join(format!("{stage}-ground.png")).to_str().unwrap(),
                        );
                    }
                }
                w.swap();
            }
            frame += 1;
            if visible {
                std::thread::sleep(
                    (start + Duration::from_secs_f64(frame as f64 / 60.))
                        .saturating_duration_since(Instant::now()),
                );
            }
            if stop {
                break;
            }
        }
        stats.write(&mut metrics, stage + 1);
        let mut low = 0f32;
        let mut high = 0f32;
        let mut roughness = 0.;
        let mut count = 0;
        for ix in -24..=72 {
            for iy in -16..=16 {
                let x = ix as f32 * 0.125;
                let y = iy as f32 * 0.125;
                let h = height(&game, x, y);
                let delta = h - height(&initial, x, y);
                low = low.min(delta);
                high = high.max(delta);
                roughness +=
                    (h * 2. - height(&game, x - 0.125, y) - height(&game, x + 0.125, y)).abs();
                count += 1;
            }
        }
        writeln!(summary,"pass {} offset={:.2} m ground change={:.3}..{:.3} m longitudinal roughness={:.2} mm, max pitch step={:.3} deg, max soil behind edge={:.3} m, ticks against trunk={trunk_stops}, felled={}",stage+1,(game.dozer.pos-origin).dot(fwd),low,high,roughness*1000./count as f32,worst_jump,max_bury,game.ground.fallen.len()).unwrap();
    }
}
