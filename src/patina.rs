//! Tileable 1.4 metre paint sample. RGBA = dirt, missing paint, grain,
//! rain streaks. All four channels are scalar data, including alpha.

const BITS: u32 = 10;
const SIZE: usize = 1 << BITS;
const MASK: usize = SIZE - 1;
const SIDE: f32 = SIZE as f32;
const ROWS_PER_WORKER: usize = SIZE / 4;

struct Random(u32);
impl Random {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0
    }

    fn unit(&mut self) -> f32 {
        (self.next() >> 8) as f32 * (1. / 16_777_216.)
    }

    fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.unit()
    }
}

fn pixel(x: i32, y: i32) -> usize {
    (((y as usize & MASK) * SIZE) + (x as usize & MASK)) * 4
}

fn fade(t: f32) -> f32 {
    t * t * (3. - 2. * t)
}
fn mix(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}
fn unorm(v: f32) -> u8 {
    (255. * v + 0.5) as u8
}

// Each octave is a periodic lattice of unit gradients. Integer rotations
// (a,b),(-b,a) keep both edges periodic without giving all octaves the
// same axis alignment. The fractional phase is in fixed point.
struct Layer {
    gradients: Vec<[f32; 2]>,
    mask: usize,
    a: i32,
    b: i32,
    phase: [i32; 2],
}

impl Layer {
    fn new(rng: &mut Random, n: usize, a: i32, b: i32) -> Self {
        debug_assert!(n.is_power_of_two());
        let gradients = (0..n * n)
            .map(|_| {
                let (s, c) = (rng.unit() * std::f32::consts::TAU).sin_cos();
                [s, c]
            })
            .collect();
        Self {
            gradients,
            mask: n - 1,
            a: a * n as i32,
            b: b * n as i32,
            phase: [
                (rng.next() & MASK as u32) as i32,
                (rng.next() & MASK as u32) as i32,
            ],
        }
    }

    #[inline(always)]
    fn sample(&self, x: i32, y: i32) -> f32 {
        let u = (self.a * x + self.b * y + self.phase[0]) as usize;
        let v = (self.a * y - self.b * x + self.phase[1]) as usize;
        let dx = (u & MASK) as f32 / SIDE;
        let dy = (v & MASK) as f32 / SIDE;
        let ix = u >> BITS;
        let iy = v >> BITS;
        let row = |j: usize, t: f32| {
            let k = (j & self.mask) * (self.mask + 1);
            let [ax, ay] = self.gradients[k + (ix & self.mask)];
            let [bx, by] = self.gradients[k + ((ix + 1) & self.mask)];
            mix(ax * dx + ay * t, bx * (dx - 1.) + by * t, fade(dx))
        };
        mix(row(iy, dy), row(iy + 1, dy - 1.), fade(dy))
    }
}

fn substrate(bytes: &mut [u8]) {
    let mut random = Random(0x9581_54bc);
    let fields = [
        (4, 1, 0),
        (4, -1, 1),
        (8, 1, 1),
        (8, 2, -1),
        (16, 2, 1),
        (64, 1, 0),
        (32, 3, 2),
        (128, 1, -2),
        (256, 1, 1),
    ]
    .map(|(n, a, b)| Layer::new(&mut random, n, a, b));
    std::thread::scope(|scope| {
        for (i, stripe) in bytes
            .as_chunks_mut::<{ SIZE * ROWS_PER_WORKER * 4 }>()
            .0
            .iter_mut()
            .enumerate()
        {
            let layers = &fields;
            let mut rng = Random(random.next());
            scope.spawn(move || {
                for (j, p) in stripe.as_chunks_mut::<4>().0.iter_mut().enumerate() {
                    let x = (j & MASK) as i32;
                    let y = (j / SIZE + i * ROWS_PER_WORKER) as i32;
                    let [a, b, c, d, e, f, g, h, k] = layers.each_ref().map(|l| l.sample(x, y));
                    let grain = rng.unit() - 0.5;
                    let dirt = a
                        + 0.93 * b
                        + 0.88 * c
                        + 0.76 * d
                        + 0.65 * e
                        + 0.53 * f
                        + 0.42 * g
                        + 0.32 * h
                        + 0.22 * k;
                    p[0] = unorm(0.50 + 0.388 * dirt + 0.078 * (rng.unit() - 0.5));
                    p[2] = unorm(
                        0.50 + 0.46 * grain + 0.18 * e - 0.21 * f + 0.28 * g + 0.23 * h + 0.21 * k,
                    );
                }
            });
        }
    });
}

// A chip has a rough edge in its own local frame. Both exposed metal and
// surrounding fibres pick up the same grain as the underlying coat.
fn chip(bytes: &mut [u8], x: f32, y: f32, r: f32, squash: f32, alpha: f32) {
    let extent = (r * 1.64 + 0.4).ceil() as i32;
    for j in -extent..=extent {
        for i in -extent..=extent {
            let px = x.floor() as i32 + i;
            let py = y.floor() as i32 + j;
            let dx = px as f32 - x;
            let dy = (py as f32 - y) / squash;
            let k = pixel(px, py);
            let edge = (bytes[k + 2] as f32 - 127.5) / 255.;
            let radial = (dx * dx + dy * dy).sqrt();
            let amount = (r * (1. + edge * 1.28) - radial + 0.36).clamp(0., 1.);
            bytes[k + 1] = bytes[k + 1].max(unorm(alpha * amount));
        }
    }
}

fn damage(bytes: &mut [u8], rng: &mut Random) {
    for _ in 0..512 {
        let x = rng.range(0., SIDE);
        let y = rng.range(0., SIDE);
        let r = 0.76 + 5.25 * rng.unit().powi(5);
        chip(bytes, x, y, r, rng.range(0.51, 1.), rng.range(0.73, 1.));
        for _ in 0..rng.next() % 6 {
            let x = x + r * rng.range(-2.6, 2.6);
            let y = y + r * rng.range(-1.6, 1.6);
            chip(
                bytes,
                x,
                y,
                r * rng.range(0.21, 0.65),
                0.79,
                rng.range(0.71, 1.),
            );
        }
    }
    // Abrasions share local direction in small groups. Individual cuts
    // taper at the ends, curve gently and break over undamaged flecks.
    for _ in 0..105 {
        let origin = [rng.range(0., SIDE), rng.range(0., SIDE)];
        let (s, c) = rng.range(0., std::f32::consts::TAU).sin_cos();
        let len = 8. + rng.unit().powi(3) * 174.;
        let curve = rng.range(-0.085, 0.085) * len;
        for mark in 0..=rng.next() % 3 {
            let strength = if mark == 0 { 1. } else { rng.range(0.41, 0.82) };
            let width = rng.range(0.50, 1.33) * strength;
            let offset = mark as f32 * rng.range(-8., 8.);
            let drift = mark as f32 * rng.range(-2., 2.);
            let steps = (len * strength * 1.65) as i32;
            let mut break_at = rng.range(0.12, 0.87);
            let mut err = 0.;
            for step in 0..steps {
                let t = step as f32 / steps as f32;
                err = 0.93 * err + rng.range(-0.15, 0.15);
                if t > break_at && t < break_at + 0.045 {
                    continue;
                }
                if t > break_at {
                    break_at += rng.range(0.14, 0.66);
                }
                let envelope = 4. * t * (1. - t);
                let along = len * strength * t;
                let across = offset + drift * t + curve * envelope + err;
                let x = origin[0] + c * along - s * across;
                let y = origin[1] + s * along + c * across;
                let r = width * (0.39 + 0.61 * envelope) * rng.range(0.7, 1.19);
                chip(bytes, x, y, r, 1., strength);
            }
        }
    }
}

fn runoff(bytes: &mut [u8], rng: &mut Random) {
    for _ in 0..53 {
        let top = rng.range(0., SIDE);
        let x0 = rng.range(0., SIDE);
        let slope = rng.range(-0.059, 0.059);
        let length = 28. + rng.unit().powi(2) * 217.;
        for i in 0..=rng.next() % 3 {
            let x0 = x0 + i as f32 * rng.range(-9., 9.);
            let top = top + rng.range(-6., 6.);
            let width = rng.range(1.2, 5.6);
            let length = length * rng.range(0.55, 1.22);
            let strength = rng.range(0.31, 0.98);
            let mut wobble = 0.;
            let mut film = 1.;
            for j in 0..length as i32 {
                let t = j as f32 / length;
                let y = top.floor() as i32 - j;
                wobble = 0.94 * wobble + rng.range(-0.22, 0.22);
                film = (film * 0.945 + 0.055 + rng.range(-0.12, 0.12)).clamp(0.36, 1.2);
                let x = x0 + slope * j as f32 + wobble;
                let k = pixel(x.floor() as i32, y);
                let bead = (1. - (t - 0.926).abs() * 30.).max(0.);
                let streak =
                    width * (1.10 - 0.58 * t + 0.34 * bead) * (0.66 + bytes[k] as f32 / 390.);
                let fade_in = fade((t * 11.).min(1.));
                let fade_out = fade(((1. - t) * 9.).min(1.));
                let power = strength * fade_in * fade_out * (1. - 0.45 * t + 0.33 * bead) * film;
                let limit = (streak * 2.7).ceil() as i32;
                for n in -limit..=limit {
                    let p = x.floor() as i32 + n;
                    let d = (p as f32 - x).abs() / streak;
                    let k = pixel(p, y);
                    let core = fade((1. - d).max(0.));
                    let halo = fade((1. - d / 2.7).max(0.));
                    let grain = 0.63 + bytes[k + 2] as f32 / 336.;
                    let a = power * grain * (core * 0.68 + halo * 0.32);
                    bytes[k + 3] = bytes[k + 3].max(unorm(a));
                }
            }
        }
    }
}

pub fn map() -> Vec<u8> {
    let mut bytes = vec![0; SIZE * SIZE * 4];
    substrate(&mut bytes);
    let mut rng = Random(0xa6c0_4413);
    damage(&mut bytes, &mut rng);
    runoff(&mut bytes, &mut rng);
    bytes
}
