use crate::{
    game::Game,
    mesh::{Mesh, Vertex},
    render::{self, Batch},
    window::{Font, Window},
};
use glam::vec3;
use glow::{self as gl, HasContext, NativeProgram};

const INK: u32 = 0x10191e;
const WHITE: u32 = 0xfafcfd;
const MUTE: u32 = 0xd3dce2;
const AMBER: u32 = 0xffcf62;
const VERT: &str = r#"#version 430 core
layout(location=0) in vec3 p;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 c;
layout(location=3) in float kind;
out vec4 color;
out vec2 uv;
out vec2 dim;
flat out float radius;
uniform vec2 size;
void main(){
    gl_Position=vec4((p.xy/size*2.-1.)*vec2(1,-1),0,1);
    color=vec4(c,p.z);uv=normal.xy;dim=vec2(normal.z,kind);radius=kind<0.?-1.:min(12.,min(kind,normal.z)*0.5);
}"#;
const FRAG: &str = r#"#version 430 core
layout(binding=15)uniform sampler2D letters;
in vec4 color;
in vec2 uv;
in vec2 dim;
flat in float radius;
out vec4 outColor;
void main(){
    float opacity;
    if(radius<0.)opacity=texture(letters,uv).r;
    else{
        vec2 q=abs(uv-.5)*dim-dim*0.5+radius;
        opacity=1.-smoothstep(-.7,.7,length(max(q,0.))-radius);
    }
    outColor=vec4(color.rgb,color.a*opacity);
}"#;

pub struct Hud {
    pub help: bool,
    pub paused: bool,
    pub large: bool,
    pub show: bool,
    pub stats: bool,
    pub muted: bool,
    pub reset: bool,
    pub fps: f32,
    mesh: Mesh,
    batch: Batch,
    program: NativeProgram,
    font: Font,
    last: String,
}
const COMMON: &[(&str, &str)] = &[
    ("F", "Nouse koneeseen tai poistu"),
    ("H     F3     F4", "Mittarit, ruutuaika, tekstikoko"),
    ("F2     M", "Reunanpehmennys, mykistys"),
    ("F5     F9", "Tallenna tai aloita uusi maailma"),
    ("Esc     Enter", "Tauko, tallenna ja poistu tauolta"),
];
const VEHICLE: &[(&str, &str)] = &[
    ("Hiiri", "Käännä kameraa liikuttamalla hiirtä"),
    ("C     Home", "Vaihda kameraa tai palauta näkymä"),
    ("Rulla", "Lähennä tai loitonna"),
];

fn direction(delta: glam::Vec2, look: f32) -> &'static str {
    let a = delta.to_angle() - look;
    let sector = (a / std::f32::consts::FRAC_PI_4).round() as i32;
    [
        "edessä",
        "etuviistossa oikealla",
        "oikealla",
        "takaviistossa oikealla",
        "takana",
        "takaviistossa vasemmalla",
        "vasemmalla",
        "etuviistossa vasemmalla",
    ][sector.rem_euclid(8) as usize]
}

fn controls(g: &Game) -> (&'static str, &'static [(&'static str, &'static str)]) {
    if g.walker.is_some() {
        (
            "Jalan",
            &[
                ("W A S D", "Liiku, juokse pitämällä Shift"),
                ("Hiiri tai nuolet", "Katso ympärillesi"),
                ("H", "Näytä koneiden suunnat ja etäisyydet"),
            ],
        )
    } else if g.dozer_active {
        (
            "Puskukone",
            &[
                ("W S     A D", "Aja ja käänny"),
                ("Alas / ylös", "Nosta tai laske terää"),
                ("Vasen / oikea", "Kallista terää"),
                ("Q / E     V", "Suuntaa terää, V oikaisee"),
                ("N", "Kytke terän kellunta päälle tai pois"),
            ],
        )
    } else {
        (
            "Kaivinkone",
            &[
                ("Nuolet", "Aja ja käänny teloilla"),
                ("A / D", "Käännä ylävaunua"),
                ("W / S", "Ojenna tai vedä kaivuvartta"),
                ("K / I", "Nosta tai laske puomia"),
                ("J / L", "Sulje tai avaa kauha"),
                ("B / N     V", "Kallista kauhaa, V oikaisee"),
                ("X", "Louhi kauhan kohdalta"),
            ],
        )
    }
}
impl Hud {
    pub unsafe fn new(w: &Window) -> Self {
        let ctx = &w.gl;
        let font = Font::load();
        render::texture(ctx, 15, (1024, 1024), gl::R8, Some(&font.bitmap));
        Self {
            font,
            help: false,
            paused: false,
            show: false,
            stats: false,
            large: false,
            muted: false,
            reset: false,
            fps: 0.,
            last: String::new(),
            mesh: Mesh::default(),
            batch: Batch::new(ctx, &Mesh::default()),
            program: render::program(ctx, VERT, FRAG),
        }
    }
    fn quad(&mut self, rect: [f32; 4], c: u32, a: f32, glyph: Option<usize>) {
        let [x, y, w, h] = rect;
        let color = vec3((c >> 16) as f32, ((c >> 8) & 255) as f32, (c & 255) as f32) / 255.;
        let id = self.mesh.vertices.len() as u32;
        for (u, v) in [(0., 0.), (1., 0.), (1., 1.), (0., 1.)] {
            let (normal, material) = if let Some(i) = glyph {
                (
                    vec3(
                        ((i % 16) as f32 * 64. + 0.5 + u * 63.) / 1024.,
                        ((i / 16) as f32 * 64. + 0.5 + v * 63.) / 1024.,
                        0.,
                    ),
                    -1.,
                )
            } else {
                (vec3(u, v, w), h)
            };
            self.mesh.vertices.push(Vertex {
                pos: vec3(x + u * w, y + v * h, a),
                normal,
                color,
                material,
            });
        }
        self.mesh
            .indices
            .extend_from_slice(&[id, id + 1, id + 2, id + 2, id + 3, id]);
    }
    fn panel(&mut self, x: f32, y: f32, w: f32, h: f32) {
        self.quad([x, y, w, h], INK, 0.89, None);
    }
    fn label(&mut self, x: f32, y: f32, s: &str, size: f32, c: u32) {
        let q = size / 43.;
        let mut cursor = x;
        for ch in s.chars() {
            let i = if ch == '€' { 128 } else { ch as usize };
            if i >= 256 {
                continue;
            }
            if ch != ' ' {
                self.quad(
                    [cursor - 4. * q, y - 4. * q, 64. * q, 64. * q],
                    c,
                    1.,
                    Some(i),
                );
            }
            cursor += self.font.advance[i] * q;
        }
    }
    pub fn blocked(&self) -> bool {
        self.help || self.paused || self.reset
    }
    pub unsafe fn draw(&mut self, w: &Window, g: &Game, announce: bool) {
        let scale = (w.height as f32 / 1080.).min(w.width as f32 / 1500.)
            * if self.large { 1.42 } else { 1. };
        let sw = w.width as f32 / scale;
        let sh = w.height as f32 / scale;
        self.mesh.vertices.clear();
        self.mesh.indices.clear();
        let (mode, help) = controls(g);
        let mut spoken = String::new();
        if !self.blocked() {
            if self.show {
                if let Some(p) = g.walker {
                    self.panel(32., 32., 496., 88.);
                    for (i, (name, pos)) in [("Kaivuri", g.pos), ("Puskukone", g.dozer.pos)]
                        .into_iter()
                        .enumerate()
                    {
                        let line = format!(
                            "{}   {:.0} m   {}",
                            name,
                            p.distance(pos),
                            direction(pos - p, g.look)
                        );
                        self.label(56., 44. + 32. * i as f32, &line, 20., WHITE);
                        spoken.push_str(&format!("{line}. "));
                    }
                } else {
                    let readout = if g.dozer_active {
                        format!(
                            "Terä {:.2} m     {}",
                            g.dozer.lift,
                            if g.dozer.float {
                                "Kellunta"
                            } else {
                                "Käsiohjaus"
                            }
                        )
                    } else {
                        format!(
                            "Kauha {:.0} l      Kallistus {:.0}°",
                            g.load() * 1000.,
                            g.tilt.to_degrees()
                        )
                    };
                    self.panel(32., 32., 368., 52.);
                    self.label(56., 44., &readout, 20., WHITE);
                    spoken = readout;
                }
            }
            if self.stats {
                self.panel(sw - 292., 32., 260., 52.);
                self.label(
                    sw - 268.,
                    44.,
                    &format!("{:.0} FPS     {:.2} ms", self.fps, 1000. / self.fps.max(1.)),
                    20.,
                    WHITE,
                );
            }
            if g.notice > 0. {
                self.panel(sw * 0.5 - 268., sh - 96., 536., 56.);
                self.label(sw * 0.5 - 244., sh - 82., g.message, 20., WHITE);
            }
        }
        if self.blocked() {
            self.quad([-24., -24., sw + 48., sh + 48.], 0x071118, 0.54, None);
            let x = sw * 0.5 - 346.;
            if self.help {
                let vehicle = if g.walker.is_some() { &[][..] } else { VEHICLE };
                let height = 112. + 36. * (help.len() + vehicle.len() + COMMON.len()) as f32;
                let y = (sh - height) * 0.5;
                self.panel(x, y, 692., height);
                self.label(x + 36., y + 28., mode, 32., WHITE);
                self.label(x + 538., y + 37., "F1   Sulje", 20., AMBER);
                spoken = format!("Ohjaus. {mode}. ");
                for (i, (key, what)) in help.iter().chain(vehicle).chain(COMMON).enumerate() {
                    let dy = y + 87. + i as f32 * 36.;
                    self.label(x + 36., dy, key, 20., AMBER);
                    self.label(x + 225., dy, what, 20., WHITE);
                    spoken.push_str(&format!("{key} {what}. "));
                }
            } else {
                let y = sh * 0.5 - 112.;
                self.panel(x, y, 692., 224.);
                let (title, line, buttons) = if self.reset {
                    (
                        "Aloitetaanko uusi maailma?",
                        "Nykyinen maasto ja koneiden sijainnit korvautuvat.",
                        "Enter   Aloita alusta          Esc   Peru",
                    )
                } else {
                    (
                        "Tauko",
                        "Voit jatkaa samasta paikasta seuraavalla kerralla.",
                        "Esc   Jatka        F1   Ohje        Enter   Tallenna ja poistu",
                    )
                };
                self.label(x + 36., y + 32., title, 32., WHITE);
                self.label(x + 36., y + 97., line, 20., MUTE);
                self.label(x + 36., y + 156., buttons, 20., AMBER);
                spoken = format!("{title} {line} {buttons}");
            }
        } else {
            spoken.push_str(&format!(" {mode}. F1 ohje."));
            if g.notice > 0. {
                spoken.push_str(g.message);
            }
        }
        if announce && spoken != self.last {
            w.announce(&spoken);
            self.last = spoken;
        }
        if self.mesh.indices.is_empty() {
            return;
        }
        let ctx = &w.gl;
        ctx.use_program(Some(self.program));
        ctx.enable(gl::BLEND);
        ctx.uniform_2_f32(
            ctx.get_uniform_location(self.program, "size").as_ref(),
            sw,
            sh,
        );
        self.batch.upload(ctx, &self.mesh, true);
        self.batch.draw(ctx);
        ctx.disable(gl::BLEND);
    }
}

#[cfg(test)]
mod tests {
    use super::direction;
    use glam::Vec2;
    use std::f32::consts::{PI, TAU};

    #[test]
    fn relative_bearings_follow_the_player_across_angle_wrap() {
        assert_eq!(direction(Vec2::Y, 0.), "oikealla");
        assert_eq!(direction(Vec2::Y, PI), "vasemmalla");
        assert_eq!(direction(Vec2::X, TAU), "edessä");
        assert_eq!(direction(Vec2::X, -PI), "takana");
    }
}
