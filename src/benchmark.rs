//! Repeatable manual controls for the unattended trial, stills and proof film.
use crate::{compute::Soil, hud::Hud, render::capture, Camera, Game, Input, Renderer, Window};
use glam::{vec2, Vec2};
use glow::HasContext;
use std::{fmt::Write, time::Instant};

pub(crate) const FRAMES: usize = 1800;
const WARM: usize = 180;
const DT: f32 = 1. / 60.;
const BLAST: usize = 494;
const LEAVE: usize = 590;
const BOARD: usize = 719;
const MOUND: Vec2 = vec2(4., 8.);
const STAGES: [&str; 8] = [
    "Dig", "Swing", "Tip", "Blast", "Walk", "Grade", "Drive", "Idle",
];

pub(crate) fn script(i: usize, g: &Game) -> Input {
    let mut keys = Input::default();
    match i {
        // Same consecutive valve strokes as the manual excavation test.
        0..50 => keys.lift = -1.,
        50..88 => {
            keys.reach = -1.;
            keys.curl = -1.;
        }
        88..188 => keys.lift = 1.,
        188..264 => keys.swing = 1.,
        264..418 => keys.curl = 1.,
        418..494 => keys.swing = -1.,
        BLAST => keys.blast = true,
        LEAVE | BOARD => keys.enter = true,
        591..719 => {
            // Walk around the back of the parked excavator. Face the dozer
            // while using forward and side input to follow two waypoints.
            if let Some(p) = g.walker {
                let toward = g.dozer.pos - p;
                let bearing = toward.to_angle() - g.look;
                keys.swing = (bearing.sin().atan2(bearing.cos()) / (1.95 * DT)).clamp(-1., 1.);
                let front = Vec2::from_angle(g.look + keys.swing * 1.95 * DT);
                let waypoint = if i < 636 {
                    vec2(-3.95, -2.97)
                } else {
                    g.dozer.pos - Vec2::Y * 3.1
                };
                let dir = ((waypoint - p) / (5.4 * DT)).clamp_length_max(1.);
                keys.drive = dir.dot(front);
                keys.turn = dir.dot(front.perp());
                keys.sprint = true;
            }
        }
        720..1760 => {
            let d = &g.dozer;
            // Cut the first bank, lift clear, then arc south around the spoil
            // and straighten out on the road. No position or soil shortcuts.
            let grading = d.pos.x < 2.15 && i < 1120;
            // Take a shallow pass through the stockpile. Roll the lift
            // valve back as the bank builds, before reaching drawbar stall.
            let height = if grading {
                0.02 + 0.53 * crate::terrain::smooth(-2.95, 0.12, d.pos.x)
            } else {
                1.10
            };
            if (height - d.lift).abs() > 0.008 {
                keys.lift = ((height - d.lift) / (DT * 1.15)).clamp(-1., 1.);
            }
            if i >= 751 {
                keys.drive = 1.;
            }
            if grading {
                if d.angle < 0.13 {
                    keys.swing = 0.5;
                }
            } else {
                keys.level_bucket = d.angle.abs() > 0.001;
                let heading = if d.pos.x < 12.5 { 0.94 } else { 0.24 };
                keys.turn = ((heading - d.yaw) * 7.5).clamp(-1., 1.);
            }
        }
        _ => (),
    }
    keys
}

fn stage(i: usize, g: &Game) -> usize {
    if g.walker.is_some() {
        4
    } else if g.dozer_active {
        if i >= 1760 {
            7
        } else if g.dozer.pos.x < 2.15 && i < 1120 {
            5
        } else {
            6
        }
    } else {
        match i {
            0..188 => 0,
            188..264 | 418..494 => 1,
            264..418 => 2,
            BLAST..LEAVE => 3,
            _ => 7,
        }
    }
}

#[derive(Default)]
struct Trial {
    counts: [usize; STAGES.len()],
    blasts: usize,
    peak_grains: usize,
    peak_flying: f32,
    peak_load: f32,
    empty_after_tip: bool,
    grade_grains: usize,
    mound_before: f32,
    mound_cut: f32,
    blocked: usize,
    peak_distance: f32,
    shifted: usize,
    origin: Vec2,
}
impl Trial {
    fn observe(&mut self, i: usize, g: &Game, keys: Input) -> usize {
        let state = stage(i, g);
        self.counts[state] += 1;
        self.peak_grains = self.peak_grains.max(g.grains.len());
        self.peak_flying = self
            .peak_flying
            .max(g.grains.iter().map(|grain| grain.volume).sum());
        self.peak_load = self.peak_load.max(g.load());
        self.blasts += usize::from(g.detonate);
        if i == 417 {
            self.empty_after_tip = g.load() < 0.00001 && g.grains.is_empty();
        }
        if i == BOARD {
            self.mound_before = g.ground.height(MOUND);
        }
        if g.dozer_active {
            if state == 5 {
                self.grade_grains = self.grade_grains.max(g.grains.len());
                self.mound_cut = self
                    .mound_cut
                    .max(self.mound_before - g.ground.height(MOUND));
            }
            self.blocked += usize::from(keys.drive > 0.5 && g.speed.abs() < 0.005);
            self.peak_distance = self.peak_distance.max(g.dozer.pos.length());
        }
        if g.ground.origin != self.origin {
            self.shifted += 1;
            self.origin = g.ground.origin;
        }
        state
    }
    fn describe(&self, g: &Game, soil: &Soil) -> String {
        format!("Frames {:?} = {:?} | blasts {} | OpenCL dispatches {}\nPeak flying parcels {}, airborne volume {:.4} m3, bucket {:.4} m3, emptied {}\nBlade grading: peak {} parcels, mound lowered {:.3} m at (4,8)\nDozer travel {:.2} m, farthest from world origin {:.2} m, end ({:.2},{:.2}) m, stopped under power {} ticks, terrain window moved {} times",
            STAGES,self.counts,self.blasts,soil.dispatches,self.peak_grains,self.peak_flying,self.peak_load,self.empty_after_tip,
            self.grade_grains,self.mound_cut,g.dozer.travel,self.peak_distance,g.dozer.pos.x,g.dozer.pos.y,self.blocked,self.shifted)
    }
    fn verify(&self, g: &Game) {
        assert!(
            self.counts.iter().all(|n| *n > 0),
            "missing phase {:?}",
            self.counts
        );
        assert!(self.peak_load > 0.15 && self.empty_after_tip && self.blasts == 1);
        assert!(
            g.dozer_active && self.mound_cut > 0.08 && self.grade_grains > 0,
            "dozer active {} cut {} grains {}",
            g.dozer_active,
            self.mound_cut,
            self.grade_grains
        );
        assert!(
            g.dozer.travel > 22. && self.peak_distance > 20. && self.shifted >= 3,
            "travel {} radius {} shifts {}",
            g.dozer.travel,
            self.peak_distance,
            self.shifted
        );
    }
}

fn camera(mode: i32, angle: f32, elevation: f32, distance: f32) -> Camera {
    Camera {
        mode,
        angle,
        elevation,
        distance,
    }
}

// Render the exact same camera track for the measured run and the review film.
pub(crate) fn shot(i: usize) -> Camera {
    let ease = |a: f32, b: f32| crate::terrain::smooth(a, b, i as f32);
    match i {
        0..142 => {
            let t = ease(0., 142.);
            camera(1, -0.77 - 0.15 * t, 0.32 + 0.09 * t, 9.7 - 0.9 * t)
        }
        142..262 => {
            let t = ease(142., 262.);
            camera(0, -0.38 + 0.22 * t, 0.22 + 0.19 * t, 14.4 + 1.6 * t)
        }
        262..418 => {
            let t = ease(262., 418.);
            camera(1, -0.71 + 0.23 * t, 0.28 + 0.08 * t, 12.4 + 2.6 * t)
        }
        418..590 => {
            let t = ease(418., 590.);
            camera(0, -0.31 + 0.53 * t, 0.43 - 0.15 * t, 16.9 - 1.6 * t)
        }
        590..719 => Camera::default(),
        719..824 => {
            let t = ease(719., 824.);
            camera(0, 2.47 - 0.22 * t, 0.24 + 0.10 * t, 12.4 - 0.8 * t)
        }
        824..960 => {
            let t = ease(824., 960.);
            camera(1, 0.32 + 0.49 * t, 0.38 - 0.16 * t, 11.8 + 1.4 * t)
        }
        960..1130 => {
            let t = ease(960., 1130.);
            camera(0, 2.43 + 0.42 * t, 0.32 + 0.29 * t, 13. + 3. * t)
        }
        1130..1330 => camera(3, 0.58, 0.29, 14.65),
        1330..1570 => {
            let t = ease(1330., 1570.);
            camera(0, -0.84 + 0.44 * t, 0.27 - 0.12 * t, 14.8 - 2.7 * t)
        }
        _ => {
            let t = ease(1570., FRAMES as f32);
            camera(0, 0.72 + 0.32 * t, 0.28 + 0.48 * t, 12.8 + 8.9 * t)
        }
    }
}

fn still(i: usize) -> Option<(&'static str, Camera)> {
    Some(match i {
        0 => ("kaivuri", Camera::default()),
        14 => ("ohjaamo", camera(3, 0.58, 0.26, 14.65)),
        62 => ("leikkaus", camera(1, 0.32, 0.26, 9.9)),
        80 => ("kaivu", camera(1, -0.84, 0.37, 8.7)),
        96 => ("valli", camera(1, -0.89, 0.41, 8.3)),
        167 => ("kuorma", camera(0, -0.38, 0.17, 13.4)),
        184 => ("kauha", camera(1, -0.82, 0.55, 7.8)),
        302 => ("kippaus", camera(0, -0.32, 0.39, 15.1)),
        320 => ("virtaus", camera(1, -0.6, 0.22, 12.6)),
        336 => ("putoaminen", camera(1, -0.71, 0.24, 13.5)),
        410 => ("kasa", camera(1, -0.43, 0.53, 15.6)),
        517 => ("louhinta", camera(0, 0.77, 0.37, 16.7)),
        584 => ("kraatteri", camera(1, -0.62, 0.63, 17.4)),
        664 => ("jalkaisin", Camera::default()),
        738 => ("puskukone", camera(0, 0.87, 0.23, 12.4)),
        823 => ("pusku", camera(0, 0.84, 0.21, 11.4)),
        864 => ("tera", camera(1, 0.65, 0.32, 11.3)),
        930 => ("tasaus", camera(0, 0.85, 0.28, 12.6)),
        1060 => ("ajoura", camera(2, 0.05, 1.08, 13.2)),
        1210 => ("puskukone-ohjaamo", shot(i)),
        1460 => ("ajo", shot(i)),
        1780 => ("rinne", camera(0, 0.96, 0.46, 18.)),
        _ => return None,
    })
}

pub unsafe fn run(
    w: &mut Window,
    r: &mut Renderer,
    hud: &mut Hud,
    g: &mut Game,
    soil: &mut Soil,
    captures: bool,
) {
    let mut rows = Vec::with_capacity(FRAMES);
    let mut trial = Trial::default();
    let ctx = &w.gl;
    let mut summary = format!(
        "Dirt RS | {} x {} | OpenGL {} | {} | OpenCL {}\n",
        w.width,
        w.height,
        ctx.get_parameter_string(glow::VERSION),
        ctx.get_parameter_string(glow::RENDERER),
        soil.device
    );
    if captures {
        let mut start = Game::start();
        r.draw(w, &mut start, Camera::default());
        capture(w, "docs/aloitus.png");
        hud.draw(w, &start, false);
        capture(w, "docs/peli.png");
        r.draw(w, &mut start, Camera::default());
        hud.show = true;
        hud.draw(w, &start, false);
        capture(w, "docs/suunnat.png");
        hud.show = false;
        r.draw(w, &mut start, Camera::default());
        hud.help = true;
        hud.large = true;
        hud.draw(w, &start, false);
        capture(w, "docs/ohjaus.png");
        hud.help = false;
        hud.large = false;
    }
    let start = if captures { 0 } else { WARM };
    for frame in 0..FRAMES + start {
        let timer = Instant::now();
        let i = frame.saturating_sub(start);
        let keys = script(i, g);
        let state = if frame >= start {
            g.step(keys, DT, soil);
            trial.observe(i, g, keys)
        } else {
            0
        };
        let update = timer.elapsed();
        if captures {
            let Some((name, cam)) = still(i) else {
                continue;
            };
            r.draw(w, g, cam);
            capture(w, &format!("docs/{name}.png"));
        } else {
            r.draw(w, g, shot(i));
            hud.draw(w, g, false);
        }
        let submitted = timer.elapsed();
        ctx.finish();
        let finished = timer.elapsed();
        w.swap();
        let total = timer.elapsed();
        assert_eq!(ctx.get_error(), glow::NO_ERROR);
        if frame >= start {
            rows.push((
                state,
                total.as_secs_f64() * 1000.,
                update.as_secs_f64() * 1000.,
                submitted.as_secs_f64() * 1000.,
                finished.as_secs_f64() * 1000.,
            ));
        }
    }
    trial.verify(g);
    if captures {
        return;
    }
    writeln!(summary,"VSync off | hidden WGL | glFinish + SwapBuffers | {WARM} warmup | fixed simulation dt 1/60 s | HUD default (instruments off) | audio off | 4x MSAA {}",r.smooth).unwrap();
    writeln!(summary, "{}", trial.describe(g, soil)).unwrap();
    let mut csv =
        String::from("frame,state,frame_ms,simulation_ms,submit_ms,gpu_wait_ms,swap_ms\n");
    for (i, (s, t, a, b, c)) in rows.iter().enumerate() {
        writeln!(
            csv,
            "{i},{s},{t:.5},{a:.5},{:.5},{:.5},{:.5}",
            b - a,
            c - b,
            t - c
        )
        .unwrap();
    }
    for (s, name) in STAGES.into_iter().chain(["Total"]).enumerate() {
        let mut v: Vec<_> = rows
            .iter()
            .filter(|x| s == STAGES.len() || x.0 == s)
            .map(|x| x.1)
            .collect();
        v.sort_unstable_by(f64::total_cmp);
        let n = v.len();
        let q = |x: usize| v[(n * x).div_ceil(100) - 1];
        let avg = v.iter().sum::<f64>() / n as f64;
        let over = v.iter().filter(|t| **t > 1000. / 60.).count();
        writeln!(summary,"{name:6} n={n:4} mean={avg:.3}ms FPS={:.1} p50={:.3} p95={:.3} p99={:.3} max={:.3}ms >16.667ms={over}",1000./avg,q(50),q(95),q(99),v[n-1]).unwrap();
    }
    std::fs::write("frames.csv", csv).unwrap();
    std::fs::write("benchmark.txt", summary).unwrap();
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn manual_excavation_walk_grade_and_travel() {
        let mut g = Game::new();
        let mut soil = Soil::new(crate::terrain::N, crate::terrain::STEP);
        let mut trial = Trial::default();
        for i in 0..FRAMES {
            let k = script(i, &g);
            g.step(k, DT, &mut soil);
            trial.observe(i, &g, k);
        }
        println!("{}", trial.describe(&g, &soil));
        trial.verify(&g);
        assert_eq!(trial.blocked, 0, "dozer stopped under power");
    }
}
