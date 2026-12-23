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
use std::io::{self, Write};
use window::Window;

mod sound {
    include!(concat!(env!("OUT_DIR"), "/mixer.rs"));
    use super::Game;
    pub(super) struct Voice(Mixer);
    impl Voice {
        pub(super) fn new() -> Self {
            Self(Mixer::new())
        }
        pub(super) fn write(
            &mut self,
            g: &Game,
            blast: bool,
            mute: bool,
            stream: &mut impl std::io::Write,
        ) -> std::io::Result<()> {
            let controls = Controls {
                travel: g.belt_activity(),
                hydraulics: g.hydraulic.clamp(0., 1.),
                gravel: g.gravel.clamp(0., 1.),
                blast,
                muted: mute || g.walker.is_some(),
                stop: false,
            };
            let mut pcm = [[0; 2]; FRAMES];
            self.0.render(controls, &mut pcm);
            stream.write_all(bytemuck::cast_slice(pcm.as_flattened()))
        }
    }
}

const TICKS: usize = benchmark::FRAMES;

fn main() -> io::Result<()> {
    let w = Window::new(true);
    assert_eq!((w.width, w.height), (1920, 1080));
    let mut game = Game::new();
    let mut soil = compute::Soil::new(terrain::N, terrain::STEP);
    let mut scene = unsafe { Renderer::new(&w, &game) };
    let mut voice = sound::Voice::new();
    let mut blocks = 0;
    let mut rgba = vec![0u8; 1920 * 1080 * 4];
    let mut output = io::stdout().lock();
    let mut pcm = io::BufWriter::new(std::fs::File::create("target/proof/kaivuu.pcm")?);
    let mut peak = [0usize; 2];
    for i in 0..TICKS {
        let keys = benchmark::script(i, &game);
        game.step(keys, 1. / 60., &mut soil);
        let machine = usize::from(game.dozer_active);
        peak[machine] = peak[machine].max(game.grains.len());
        if keys.enter || game.detonate {
            eprintln!(
                "tick {i}: walk={} dozer={} blast={}",
                game.walker.is_some(),
                game.dozer_active,
                game.detonate
            );
        }
        let mut blast = game.detonate;
        while blocks < (i + 1) * 100 / 60 {
            voice.write(&game, blast, i >= TICKS - 3, &mut pcm)?;
            // A single simulation tick can span two 10 ms mixer blocks.
            blast = false;
            blocks += 1;
        }
        if i % 2 != 0 {
            continue;
        }
        unsafe {
            scene.draw(&w, &mut game, benchmark::shot(i));
            w.gl.read_pixels(
                0,
                0,
                w.width,
                w.height,
                glow::RGBA,
                glow::UNSIGNED_BYTE,
                glow::PixelPackData::Slice(Some(&mut rgba)),
            );
            assert_eq!(w.gl.get_error(), glow::NO_ERROR);
        }
        output.write_all(&rgba)?;
    }
    output.flush()?;
    pcm.flush()?;
    eprintln!("Peak airborne soil parcels (excavator, dozer): {peak:?}");
    Ok(())
}
