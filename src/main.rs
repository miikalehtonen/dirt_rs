#![windows_subsystem = "windows"]
mod audio;
mod compute;
mod details;
mod dozer;
mod earth;
mod forest;
mod game;
mod machine;
mod mesh;
mod patina;
mod render;
mod save;
mod site;
mod surface;
mod terrain;
mod window;
use game::{Game, Input};
use glow::HasContext;
use render::{Camera, Renderer};
use window::Window;
mod benchmark;
mod hud;
use compute::Soil;
use hud::Hud;
use std::time::{Duration, Instant};

fn main() {
    let automated = std::env::args().nth(1);
    let unattended = automated.is_some();
    std::panic::set_hook(Box::new(move |p| {
        let text = format!("Dirt RS ei voinut jatkaa.\n{p}");
        let _ = std::fs::write("dirt_rs-error.txt", &text);
        if !unattended {
            window::error(&text);
        }
    }));
    let mut w = Window::new(unattended);
    let mut g = if unattended {
        Game::new()
    } else {
        Game::start()
    };
    if !unattended {
        if let Err(message) = save::load(&mut g) {
            window::error(&format!("{message}\n\nVanha työmaa säilyy. Voit aloittaa uuden siirtämällä tiedoston %LOCALAPPDATA%\\Dirt RS\\maailma.sav talteen muualle ja avaamalla pelin uudelleen."));
            return;
        }
    }
    let mut soil = Soil::new(terrain::N, terrain::STEP);
    unsafe {
        let mut r = Renderer::new(&w, &g);
        let mut hud = Hud::new(&w);
        match automated.as_deref() {
            Some("--bench-msaa") => {
                r.smooth = true;
                benchmark::run(&mut w, &mut r, &mut hud, &mut g, &mut soil, false)
            }
            Some("--bench") => benchmark::run(&mut w, &mut r, &mut hud, &mut g, &mut soil, false),
            Some("--capture") => {
                std::fs::create_dir_all("docs").expect("Kuvakansion luominen");
                benchmark::run(&mut w, &mut r, &mut hud, &mut g, &mut soil, true)
            }
            Some("--smoke") => {
                w.check_input();
                let _muted_device = audio::Audio::new().expect("WinMM");
                r.draw(&w, &mut g, Camera::default());
                hud.draw(&w, &g, false);
                w.gl.finish();
                w.swap();
                assert_eq!(w.gl.get_error(), glow::NO_ERROR);
            }
            Some(_) => panic!("Käytä valitsinta --bench, --bench-msaa, --capture tai --smoke."),
            None => play(&mut w, &mut r, &mut hud, &mut g, &mut soil),
        }
    }
}
unsafe fn play(w: &mut Window, r: &mut Renderer, h: &mut Hud, g: &mut Game, soil: &mut Soil) {
    let audio = match audio::Audio::new() {
        Ok(a) => Some(a),
        Err(_) => {
            g.info("Äänilaite ei ole käytettävissä");
            None
        }
    };
    let mut cam = Camera::default();
    r.draw(w, g, cam);
    h.draw(w, g, true);
    w.swap();
    w.show();
    let mut last = Instant::now();
    let mut accum = 0f32;
    let mut stats = last;
    let mut frames = 0;
    let mut prev_focus = true;
    const DT: f32 = 1. / 60.;
    let mut pending = Input::default();
    let mut voice = last;
    loop {
        if !w.poll() {
            match save::save(g) {
                Ok(()) => return,
                Err(msg) => {
                    window::error(&format!(
                        "Tallennus epäonnistui. {msg}\nVoit yrittää uudelleen painamalla F5."
                    ));
                    h.paused = true;
                    continue;
                }
            }
        }
        let now = Instant::now();
        let delta = now.duration_since(last).as_secs_f32().min(0.1);
        last = now;
        if !w.focus {
            pending = Input::default();
            accum = 0.;
            if prev_focus {
                h.paused = true;
                prev_focus = false;
                if let Some(a) = &audio {
                    a.update(0., 0., 0., false, true);
                }
            }
            std::thread::sleep(Duration::from_millis(32));
            continue;
        }
        prev_focus = true;
        let hit = |k: u8| w.hit[k as usize];
        if hit(27) {
            if h.reset {
                h.reset = false;
            } else if h.help {
                h.help = false;
            } else {
                h.paused = !h.paused;
            }
        }
        if hit(112) && !h.reset {
            h.help = !h.help;
        }
        if hit(113) {
            r.smooth = !r.smooth;
            g.info(if r.smooth {
                "Reunanpehmennys 4x"
            } else {
                "Reunanpehmennys pois"
            });
        }
        if hit(114) {
            h.stats = !h.stats;
        }
        if hit(115) {
            h.large = !h.large;
        }
        if hit(b'H') {
            h.show = !h.show;
        }
        if hit(b'M') {
            h.muted = !h.muted;
        }
        if hit(120) && !h.help {
            h.reset = true;
        }
        // Confirm only a prompt that has already appeared on screen.
        if hit(13) && !h.help && !hit(120) && !hit(27) && !hit(112) {
            if h.reset {
                *g = Game::start();
                r.reset_world();
                cam = Camera::default();
                h.reset = false;
                h.paused = false;
            } else if h.paused {
                match save::save(g) {
                    Ok(()) => return,
                    Err(msg) => window::error(&format!(
                        "Tallennus epäonnistui. {msg}\nVoit yrittää uudelleen painamalla F5."
                    )),
                }
            }
        }
        if hit(116) {
            if let Err(msg) = save::save(g) {
                w.release_look();
                window::error(&msg);
            } else {
                g.info("Työmaa tallennettu");
            }
        }
        let motion = w.camera_motion(!h.blocked());
        let hit = |k: u8| w.hit[k as usize];
        let axis =
            |pos: u8, neg: u8| (w.down[pos as usize] as i32 - w.down[neg as usize] as i32) as f32;
        let mut detonated = false;
        if !h.blocked() {
            if hit(36) {
                cam = Camera::default();
            }
            if hit(b'C') && g.walker.is_none() {
                cam = Camera {
                    mode: (cam.mode + 1) % 4,
                    ..Camera::default()
                };
                if cam.mode == 2 {
                    cam.elevation = 1.28;
                }
                if cam.mode == 3 {
                    cam.elevation = 0.25;
                }
            }
            if g.walker.is_some() {
                g.look += motion.0 * 0.004;
                cam.elevation =
                    (cam.elevation + motion.1 * 0.004 + axis(40, 38) * delta).clamp(-1.3, 1.3);
            } else {
                cam.angle += motion.0 * 0.005 + axis(b'P', b'O') * delta;
                cam.elevation = (cam.elevation + motion.1 * 0.004).clamp(-0.45, 1.49);
                cam.distance = (cam.distance
                    * (-0.112 * w.wheel - delta * (axis(187, 189) + axis(107, 109))).exp())
                .clamp(3.1, 29.);
            }
            accum += delta;
            pending.enter |= hit(b'F');
            pending.blast |= hit(b'X') && g.walker.is_none() && !g.dozer_active;
            pending.float |= hit(b'N') && g.dozer_active;
            while accum >= DT {
                if g.walker.is_some() {
                    pending.drive = axis(b'W', b'S');
                    pending.turn = axis(b'D', b'A');
                    pending.swing = axis(39, 37);
                    pending.sprint = w.down[16];
                } else if g.dozer_active {
                    pending.drive = axis(b'W', b'S');
                    pending.turn = axis(b'A', b'D');
                    pending.lift = axis(40, 38);
                    pending.tilt = axis(37, 39);
                    pending.swing = axis(b'Q', b'E');
                    pending.level_bucket = w.down[b'V' as usize];
                } else {
                    pending.drive = axis(38, 40);
                    pending.turn = axis(37, 39);
                    pending.swing = axis(b'A', b'D');
                    pending.reach = axis(b'W', b'S');
                    pending.lift = axis(b'K', b'I');
                    pending.curl = axis(b'L', b'J');
                    pending.tilt = axis(b'B', b'N');
                    pending.level_bucket = w.down[b'V' as usize];
                }
                let walking = g.walker.is_some();
                g.step(pending, DT, soil);
                if walking != g.walker.is_some() {
                    cam = Camera::default();
                }
                detonated |= g.detonate;
                pending = Input::default();
                accum -= DT;
            }
        } else {
            pending = Input::default();
            accum = 0.;
        }
        if let Some(a) = &audio {
            a.update(
                g.belt_activity(),
                g.hydraulic,
                g.gravel,
                detonated,
                h.muted || h.blocked() || g.walker.is_some(),
            );
        }
        frames += 1;
        if stats.elapsed().as_secs_f32() >= 0.5 {
            h.fps = frames as f32 / stats.elapsed().as_secs_f32();
            stats = now;
            frames = 0;
        }
        let speak = voice.elapsed().as_millis() > 650 || hit(112) || hit(27) || hit(120);
        if speak {
            voice = now;
        }
        r.draw(w, g, cam);
        h.draw(w, g, speak);
        w.swap();
        if h.blocked() {
            std::thread::sleep(Duration::from_millis(22));
        }
    }
}
