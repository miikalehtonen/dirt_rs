//! A 48 kHz stereo mix driven by machine state. Only the worker touches WinMM.
use std::{
    cell::UnsafeCell,
    f32::consts::TAU,
    mem::size_of,
    os::windows::io::{AsRawHandle, FromRawHandle, OwnedHandle},
    ptr::{addr_of, null, null_mut},
    sync::{mpsc, Arc, Mutex},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};
use windows_sys::Win32::{
    Foundation::WAIT_FAILED,
    Media::Audio::*,
    System::Threading::{CreateEventW, WaitForSingleObject},
};

const RATE: u32 = 48_000;
const FRAMES: usize = RATE as usize / 100;
type Samples = [[i16; 2]; FRAMES];

#[derive(Clone, Copy, Default)]
struct Controls {
    travel: f32,
    hydraulics: f32,
    gravel: f32,
    blast: bool,
    muted: bool,
    stop: bool,
}

pub struct Audio {
    controls: Arc<Mutex<Controls>>,
    worker: Option<JoinHandle<()>>,
}

impl Audio {
    pub fn new() -> Result<Self, String> {
        let controls = Arc::new(Mutex::new(Controls {
            muted: true,
            ..Controls::default()
        }));
        let state = controls.clone();
        let (ready, status) = mpsc::sync_channel(1);
        let worker = thread::Builder::new()
            .name("Dirt RS audio".into())
            .spawn(move || {
                let device = match Device::open() {
                    Ok(d) => d,
                    Err(e) => {
                        let _ = ready.send(Err(e));
                        return;
                    }
                };
                let mut mix = Mixer::new();
                if ready.send(Ok(())).is_err() {
                    return;
                }
                if let Err(e) = device.play(&state, &mut mix) {
                    eprintln!("Dirt RS audio: {e}");
                }
            })
            .map_err(|e| e.to_string())?;
        let audio = Self {
            controls,
            worker: Some(worker),
        };
        status.recv().map_err(|e| e.to_string())??;
        Ok(audio)
    }

    pub fn update(&self, travel: f32, hydraulics: f32, gravel: f32, blast: bool, muted: bool) {
        let mut c = self.controls.lock().unwrap();
        c.travel = travel.clamp(0., 1.);
        c.hydraulics = hydraulics.clamp(0., 1.);
        c.gravel = gravel.clamp(0., 1.);
        // A single-frame trigger must survive multiple presents in one audio block.
        c.blast = !muted && (c.blast || blast);
        c.muted = muted;
    }
}

impl Drop for Audio {
    fn drop(&mut self) {
        self.controls.lock().unwrap().stop = true;
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

// WinMM writes dwFlags while a buffer is queued. Keep its header and samples
// at fixed addresses and only reuse the bytes after the driver returns them.
#[repr(C, align(8))]
struct Block {
    header: UnsafeCell<WAVEHDR>,
    samples: UnsafeCell<Samples>,
}

impl Block {
    fn queued(&self) -> bool {
        // WAVEHDR is packed. With this allocation dwFlags is 4-byte aligned.
        let flags = unsafe { addr_of!((*self.header.get()).dwFlags).read_volatile() };
        flags & WHDR_INQUEUE != 0
    }
}

struct Device {
    handle: HWAVEOUT,
    event: OwnedHandle,
    blocks: Box<[Block]>,
    prepared: usize,
}

const HEADER_SIZE: u32 = size_of::<WAVEHDR>() as u32;

fn check(status: u32) -> Result<(), String> {
    if status == 0 {
        return Ok(());
    }
    let mut message = [0u16; 256];
    unsafe { waveOutGetErrorTextW(status, message.as_mut_ptr(), message.len() as u32) };
    let end = message.iter().take_while(|&&v| v != 0).count();
    Err(format!(
        "WinMM {status} {}",
        String::from_utf16_lossy(&message[..end])
    ))
}

impl Device {
    fn open() -> Result<Self, String> {
        let format = WAVEFORMATEX {
            wFormatTag: WAVE_FORMAT_PCM as u16,
            nChannels: 2,
            nSamplesPerSec: RATE,
            nAvgBytesPerSec: RATE * 4,
            nBlockAlign: 4,
            wBitsPerSample: 16,
            cbSize: 0,
        };
        let mut handle = null_mut();
        let event = unsafe { CreateEventW(null(), 0, 0, null()) };
        if event.is_null() {
            return Err(std::io::Error::last_os_error().to_string());
        }
        let event = unsafe { OwnedHandle::from_raw_handle(event) };
        check(unsafe {
            waveOutOpen(
                &mut handle,
                WAVE_MAPPER,
                &format,
                event.as_raw_handle() as usize,
                0,
                CALLBACK_EVENT,
            )
        })?;
        let mut device = Self {
            handle,
            event,
            blocks: (0..4)
                .map(|_| Block {
                    header: UnsafeCell::new(WAVEHDR::default()),
                    samples: UnsafeCell::new([[0; 2]; FRAMES]),
                })
                .collect(),
            prepared: 0,
        };
        for b in &mut device.blocks {
            let h = b.header.get_mut();
            h.lpData = b.samples.get().cast();
            h.dwBufferLength = size_of::<Samples>() as u32;
            check(unsafe { waveOutPrepareHeader(handle, h, HEADER_SIZE) })?;
            device.prepared += 1;
        }
        Ok(device)
    }

    fn wait(&self) -> Result<(), String> {
        if unsafe { WaitForSingleObject(self.event.as_raw_handle(), 40) } == WAIT_FAILED {
            return Err(std::io::Error::last_os_error().to_string());
        }
        Ok(())
    }

    fn play(&self, state: &Mutex<Controls>, mix: &mut Mixer) -> Result<(), String> {
        let mut next = 0;
        loop {
            if self.blocks[next].queued() {
                self.wait()?;
                if self.blocks[next].queued() && state.lock().unwrap().stop {
                    return Ok(());
                }
                continue;
            }
            let controls = {
                let mut c = state.lock().unwrap();
                let snapshot = *c;
                c.blast = false;
                snapshot
            };
            let b = &self.blocks[next];
            // Only this thread submits buffers. The driver has returned this
            // block and cannot access it until the following waveOutWrite.
            mix.render(controls, unsafe { &mut *b.samples.get() });
            check(unsafe { waveOutWrite(self.handle, b.header.get(), HEADER_SIZE) })?;
            next = (next + 1) % self.blocks.len();
            if controls.stop {
                // Let the final fade play, with a bound if a device disappears.
                let end = Instant::now() + Duration::from_millis(80);
                while self.blocks.iter().any(Block::queued) && Instant::now() < end {
                    self.wait()?;
                }
                return Ok(());
            }
        }
    }
}

impl Drop for Device {
    fn drop(&mut self) {
        // Reset returns queued buffers, including on an early write failure.
        unsafe {
            waveOutReset(self.handle);
            for block in &self.blocks[..self.prepared] {
                waveOutUnprepareHeader(self.handle, block.header.get(), HEADER_SIZE);
            }
            if waveOutClose(self.handle) != 0 && self.blocks.iter().any(Block::queued) {
                // In the event of a driver failure, never free live DMA buffers.
                Box::leak(std::mem::take(&mut self.blocks));
            }
        }
    }
}

fn smooth(value: &mut f32, target: f32, speed: f32) -> f32 {
    *value += (target - *value) * speed;
    if value.abs() < 1e-12 {
        *value = 0.;
    }
    *value
}

fn oscillator(phase: &mut f32, frequency: f32) -> f32 {
    *phase = (*phase + frequency / RATE as f32).fract();
    (*phase * TAU).sin()
}

struct Noise(u32);

impl Noise {
    fn sample(&mut self) -> f32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x as i32 as f32 / 2147483648.
    }
}

#[derive(Default)]
struct Machine {
    travel: f32,
    pressure: f32,
    load: f32,
    wobble: f32,
    fire: f32,
    cylinder: usize,
    knock: f32,
    intake: f32,
    pump: f32,
    valve: f32,
    shoe: f32,
    steel: f32,
    clang: f32,
}

impl Machine {
    fn tick(&mut self, c: Controls, random: &mut Noise) -> f32 {
        let travel = smooth(&mut self.travel, c.travel, 0.0007);
        let h = smooth(&mut self.pressure, c.hydraulics, 0.0012);
        let demand = (travel * 0.76 + h * 0.69 + c.gravel * 0.3).min(1.);
        let response = if demand > self.load {
            0.00014
        } else {
            0.000045
        };
        let load = smooth(&mut self.load, demand, response);
        let jitter = smooth(&mut self.wobble, random.sample(), 0.0008);
        let rpm = 765. + 1140. * load + 530. * jitter;

        // Six cylinders, four strokes. Each ignition contributes an exhaust
        // pulse and a short irregular higher-frequency injector knock.
        self.fire += rpm / (20. * RATE as f32);
        if self.fire >= 1. {
            self.fire -= 1.;
            self.cylinder = (self.cylinder + 1) % 6;
            self.knock = 0.9 + random.sample() * 0.16;
        }
        let strength = [1., 0.89, 0.94, 1.03, 0.85, 0.96][self.cylinder];
        let a = TAU * self.fire;
        let pulse = a.sin() + 0.68 * (2. * a).sin() + 0.4 * (3. * a).sin() + 0.15 * (5. * a).sin();
        let air = smooth(&mut self.intake, random.sample(), 0.16);
        self.knock *= 0.992;
        let engine = (0.046 + 0.031 * load) * strength * pulse
            + (0.074 + 0.054 * load) * air * (0.4 + self.knock * 2.4);

        // The piston pump follows engine speed. Flow noise drops quickly
        // when a valve shuts, leaving a brief pressure-release hiss.
        let fluid = smooth(&mut self.valve, random.sample(), 0.39);
        let pump = oscillator(&mut self.pump, rpm * 0.15 + 72. * h + 18. * air);
        let hydraulic =
            h * (0.019 * pump + 0.056 * (fluid - air)) + (h - c.hydraulics).max(0.) * 0.13 * fluid;

        self.shoe += (1. + 10. * travel) / RATE as f32;
        if self.shoe >= 1. {
            self.shoe -= 1.;
            self.steel = travel * (0.85 + 0.15 * random.sample());
        }
        self.steel *= 0.9988;
        if self.steel < 1e-7 {
            self.steel = 0.;
        }
        let ring = oscillator(&mut self.clang, 481. + 57. * air);
        let tracks = self.steel * (0.058 * ring + 0.17 * fluid) + travel * 0.09 * air;
        engine + hydraulic + tracks
    }
}

#[derive(Clone, Copy, Default)]
struct Stone {
    phase: f32,
    pitch: f32,
    level: f32,
    damping: f32,
    pan: f32,
}

#[derive(Default)]
struct Earth {
    gravel: f32,
    stones: [Stone; 10],
    next: usize,
    crack: f32,
    boom: f32,
    wave: f32,
    falling: f32,
    rumble: f32,
    roll: f32,
    grit: f32,
}

impl Earth {
    fn detonate(&mut self) {
        self.crack = 1.;
        self.boom = 1.;
        self.wave = 0.;
        self.falling = 1.;
    }

    fn tick(&mut self, flow: f32, random: &mut Noise) -> (f32, f32) {
        // A descending pressure wave, a broadband front and displaced
        // material landing later. All envelopes run at the sample clock.
        let wave = oscillator(&mut self.wave, 33. + 92. * self.boom * self.boom);
        let noise = random.sample();
        let low = smooth(&mut self.rumble, noise, 0.016);
        let roll = smooth(&mut self.roll, noise, 0.081) - low;
        let grit = smooth(&mut self.grit, noise, 0.49) - roll - low;
        let shock = self.crack * (0.6 * noise + 0.9 * roll)
            + self.boom * (0.41 * wave + 3.2 * low + 0.65 * roll);
        let rubble = (self.falling - self.boom).max(0.) * 1.9;
        smooth(&mut self.crack, 0., 0.0016);
        smooth(&mut self.boom, 0., 0.000135);
        smooth(&mut self.falling, 0., 0.000027);
        let amount = (smooth(&mut self.gravel, flow, 0.00085) + rubble).min(1.);
        let mut left = shock + amount * (0.23 * roll + 0.11 * grit);
        let mut right = left;
        if random.sample() + 1. < 2. * amount * 84. / RATE as f32 {
            let size = (random.sample() + 1.) * 0.5;
            self.stones[self.next] = Stone {
                phase: 0.,
                pitch: 184. + 2340. * size * size,
                level: (0.076 + 0.072 * random.sample()) * (1. - 0.56 * size),
                damping: 0.9992 - 0.0037 * size,
                pan: random.sample() * 0.72,
            };
            self.next = (self.next + 1) % self.stones.len();
        }
        for s in &mut self.stones {
            if s.level < 0.00001 {
                continue;
            }
            let hit = s.level * (oscillator(&mut s.phase, s.pitch) + 1.8 * grit);
            left += hit * (1. - s.pan);
            right += hit * (1. + s.pan);
            s.level *= s.damping;
        }
        (left, right)
    }
}

struct Mixer {
    random: Noise,
    machine: Machine,
    earth: Earth,
    reflections: Vec<f32>,
    cursor: usize,
    wall: f32,
    gain: f32,
}

impl Mixer {
    fn new() -> Self {
        Self {
            random: Noise(0xb72d_1349),
            machine: Machine::default(),
            earth: Earth::default(),
            reflections: vec![0.; 16384],
            cursor: 0,
            wall: 0.,
            gain: 0.,
        }
    }

    fn render(&mut self, c: Controls, samples: &mut Samples) {
        if c.blast && !c.muted && !c.stop {
            self.earth.detonate();
        }
        let gain = if c.muted || c.stop { 0. } else { 1. };
        let step = (gain - self.gain) / FRAMES as f32;
        for frame in samples {
            let motor = self.machine.tick(c, &mut self.random);
            let (left, right) = self.earth.tick(c.gravel, &mut self.random);
            // Unequal wall distances produce distinct early reflections in
            // each channel. High frequencies decay on each return.
            let mask = self.reflections.len() - 1;
            let tap = |lag| self.reflections[self.cursor.wrapping_sub(lag) & mask];
            let l = tap(4601) * 0.24 + tap(13087) * 0.13;
            let r = tap(6553) * 0.22 + tap(10501) * 0.15;
            let send = motor * 0.35 + (left + right) * 0.5 + l + r;
            self.reflections[self.cursor] = smooth(&mut self.wall, send, 0.21);
            self.cursor = (self.cursor + 1) & mask;
            self.gain += step;
            let pcm = |v: f32| (self.gain * 16500. * v / (1. + v.abs())) as i16;
            frame[0] = pcm(motor + left + l);
            frame[1] = pcm(motor + right + r);
        }
        self.gain = gain;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Test the generated PCM in memory. Never open a device from a test.
    fn energy(mix: &mut Mixer, mut c: Controls, blocks: usize) -> f64 {
        let mut sum = 0.;
        let mut buf = [[0; 2]; FRAMES];
        for _ in 0..blocks {
            mix.render(c, &mut buf);
            c.blast = false;
            for &value in buf.as_flattened() {
                let v = f64::from(value) / 32768.;
                assert!(v.abs() < 0.5);
                sum += v * v;
            }
        }
        (sum / (blocks * buf.len()) as f64).sqrt()
    }

    #[test]
    fn machine_load_and_blast_envelopes() {
        let mut mix = Mixer::new();
        let mut c = Controls::default();
        let idle = energy(&mut mix, c, 100);
        assert!((0.01..0.03).contains(&idle));
        c.travel = 1.;
        assert!(energy(&mut mix, c, 100) > idle * 1.3);
        c.travel = 0.;
        c.hydraulics = 1.;
        assert!(energy(&mut mix, c, 100) > idle * 1.2);
        c.hydraulics = 0.;
        c.gravel = 1.;
        assert!(energy(&mut mix, c, 100) > idle * 1.5);
        c.gravel = 0.;
        c.blast = true;
        let shock = energy(&mut mix, c, 10);
        c.blast = false;
        let tail = energy(&mut mix, c, 75);
        assert!(shock > 1.5 * tail && tail > 1.4 * idle);
        energy(&mut mix, c, 290);
        assert!(energy(&mut mix, c, 70) < 1.1 * idle);
    }

    #[test]
    fn stereo_mute_and_shutdown() {
        let mut mix = Mixer::new();
        let mut c = Controls {
            travel: 1.,
            hydraulics: 1.,
            gravel: 1.,
            ..Controls::default()
        };
        energy(&mut mix, c, 100);
        let mut buf = [[0; 2]; FRAMES];
        mix.render(c, &mut buf);
        assert!(buf.iter().any(|p| p[0].abs_diff(p[1]) > 50));
        c.muted = true;
        mix.render(c, &mut buf);
        assert_eq!(buf.last(), Some(&[0, 0]));
        assert_eq!(energy(&mut mix, c, 30), 0.);
        c.muted = false;
        assert!(energy(&mut mix, c, 10) > 0.01);
        c.stop = true;
        mix.render(c, &mut buf);
        assert_eq!(buf.last(), Some(&[0, 0]));
    }
}
