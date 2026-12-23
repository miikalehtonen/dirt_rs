//! Persistent columns outside the moving simulation grid. Edits live either
//! in the active arrays or in the sparse store, never in both at once.
use super::{generated, smooth, strength_at, Terrain, N, STEP, VOLUME};
use glam::{IVec2, Vec2};
use std::collections::HashMap;

const CHUNK: i32 = 64;
const SHIFT: f32 = CHUNK as f32 * STEP;
const LIMIT: f32 = 5.;
const SIDE: i32 = N as i32;
type Key = [i32; 2];
type Layers = [f32; 3];

#[derive(Clone, Copy)]
pub(super) struct Column {
    pub height: f32,
    pub native: f32,
    pub bed: f32,
    pub strength: f32,
}
impl Column {
    fn at(point: IVec2) -> Self {
        let p = point.as_vec2() * STEP;
        generated(p.x, p.y)
    }
    fn initial(self) -> Layers {
        [self.height, self.bed, 0.]
    }
}

// Prepare the two leading strips over multiple ticks on approach. Only
// procedural columns are prefetched: an edit made meanwhile always wins.
#[derive(Clone)]
struct Strip {
    start: IVec2,
    width: i32,
    cells: Vec<Column>,
}
impl Strip {
    fn new(width: i32) -> Self {
        Self {
            start: IVec2::ZERO,
            width,
            cells: Vec::with_capacity(CHUNK as usize * N),
        }
    }
    fn prepare(&mut self, start: IVec2) {
        if start != self.start {
            self.start = start;
            self.cells.clear();
        }
        let count = self.cells.len();
        for n in count..(count + 1024).min(CHUNK as usize * N) {
            let i = n as i32;
            self.cells.push(Column::at(
                start + IVec2::new(i % self.width, i / self.width),
            ));
        }
    }
    fn at(&self, p: IVec2) -> Option<Column> {
        let d = p - self.start;
        if d.x < 0 || d.x >= self.width || d.y < 0 || d.y >= SIDE {
            return None;
        }
        self.cells.get((d.y * self.width + d.x) as usize).copied()
    }
}
#[derive(Clone)]
pub(super) struct Stream {
    outside: HashMap<Key, Layers>,
    east_west: Strip,
    north_south: Strip,
}
impl Stream {
    pub fn new() -> Self {
        Self {
            outside: HashMap::new(),
            east_west: Strip::new(CHUNK),
            north_south: Strip::new(SIDE),
        }
    }
    fn column(&self, p: IVec2) -> Column {
        self.east_west
            .at(p)
            .or_else(|| self.north_south.at(p))
            .unwrap_or_else(|| Column::at(p))
    }
}
// Iterate exactly the cells that do not overlap an old window offset by
// minus delta. Reversing delta yields the cells to evict. The two rectangles
// do not overlap on diagonal steps. Teleports are bounded by one window.
fn entering(delta: IVec2, mut visit: impl FnMut(usize, IVec2)) {
    let x0 = (-delta.x).clamp(0, SIDE);
    let x1 = SIDE - delta.x.clamp(0, SIDE);
    let z0 = (-delta.y).clamp(0, SIDE);
    let z1 = SIDE - delta.y.clamp(0, SIDE);
    for z in 0..SIDE {
        let span = if z < z0 || z >= z1 {
            0..SIDE
        } else if x0 > 0 {
            0..x0
        } else {
            x1..SIDE
        };
        for x in span {
            visit((z * SIDE + x) as usize, IVec2::new(x, z));
        }
    }
}
impl Terrain {
    fn corner(&self) -> IVec2 {
        (self.origin / STEP).as_ivec2() - IVec2::splat(SIDE / 2)
    }
    fn active(&self, point: IVec2) -> Option<usize> {
        let d = point - self.corner();
        if d.min_element() < 0 || d.max_element() >= SIDE {
            return None;
        }
        Some((d.x + d.y * SIDE) as usize)
    }
    fn layers(&self, k: usize) -> Layers {
        [self.cells[k][0], self.cells[k][1], self.prints[k]]
    }
    fn changed(&self, k: usize) -> bool {
        self.cells[k][0] != self.original[k]
            || self.cells[k][1] != self.original_bed[k]
            || self.prints[k] != 0.
    }
    fn load_column(&mut self, k: usize, p: IVec2) {
        let c = self.stream.column(p);
        let [h, bed, marks] = self
            .stream
            .outside
            .remove(&p.to_array())
            .unwrap_or_else(|| c.initial());
        self.cells[k] = [h, bed];
        self.prints[k] = marks;
        self.original[k] = c.height;
        self.native_surface[k] = c.native;
        self.original_bed[k] = c.bed;
        self.strength[k] = c.strength;
    }
    pub fn follow(&mut self, pos: Vec2) {
        let d = pos - self.origin;
        let old = self.corner();
        if d.abs().max_element() <= LIMIT {
            if d.x.abs() > 3. {
                let dx = if d.x > 0. { SIDE } else { -CHUNK };
                self.stream.east_west.prepare(old + IVec2::new(dx, 0));
            }
            if d.y.abs() > 3. {
                let dz = if d.y > 0. { SIDE } else { -CHUNK };
                self.stream.north_south.prepare(old + IVec2::new(0, dz));
            }
            return;
        }
        let target = (pos / SHIFT).round() * SHIFT;
        if d.x.abs() > LIMIT {
            self.origin.x = target.x;
        }
        if d.y.abs() > LIMIT {
            self.origin.y = target.y;
        }
        let new = self.corner();
        let delta = new - old;
        entering(-delta, |k, local| {
            if self.changed(k) {
                let value = self.layers(k);
                self.stream.outside.insert((old + local).to_array(), value);
            }
        });
        if delta.abs().max_element() < SIDE {
            // Memmove the contiguous overlap. The wrapped ends of rows
            // are exactly the incoming strips and will be regenerated.
            let offset = delta.x + delta.y * SIDE;
            let source = offset.max(0) as usize;
            let dest = (-offset).max(0) as usize;
            let span = source..N * N - dest;
            self.cells.copy_within(span.clone(), dest);
            self.prints.copy_within(span.clone(), dest);
            self.original.copy_within(span.clone(), dest);
            self.native_surface.copy_within(span.clone(), dest);
            self.original_bed.copy_within(span.clone(), dest);
            self.strength.copy_within(span, dest);
        }
        entering(delta, |k, local| self.load_column(k, new + local));
        self.dirty = true;
    }
    /// Integer coordinates are world grid indices, with (0,0) at zero metres.
    pub fn sample(&self, x: i32, z: i32) -> [f32; 3] {
        let key = IVec2::new(x, z);
        if let Some(k) = self.active(key) {
            return self.layers(k);
        }
        self.stream
            .outside
            .get(&[x, z])
            .copied()
            .unwrap_or_else(|| self.stream.column(key).initial())
    }
    pub fn edits(&self) -> Vec<([i32; 2], [f32; 3])> {
        let mut out: Vec<_> = self
            .stream
            .outside
            .iter()
            .map(|(&key, &state)| (key, state))
            .collect();
        let start = self.corner();
        for k in 0..N * N {
            if self.changed(k) {
                let key = start + IVec2::new((k % N) as i32, (k / N) as i32);
                out.push((key.to_array(), self.layers(k)));
            }
        }
        out.sort_unstable_by_key(|e| e.0);
        out
    }
    /// Load from a validated save. The active area is rebuilt exactly once.
    pub fn restore(&mut self, pos: Vec2, edits: Vec<([i32; 2], [f32; 3])>) {
        self.origin = (pos / SHIFT).round() * SHIFT;
        self.stream.outside = edits.into_iter().collect();
        let start = self.corner();
        for k in 0..N * N {
            self.load_column(k, start + IVec2::new((k % N) as i32, (k / N) as i32));
        }
        self.dirty = true;
    }
    pub(super) fn world_height(&self, point: Vec2) -> f32 {
        let coord = point / STEP;
        let floor = coord.floor();
        let f = coord - floor;
        let p = floor.as_ivec2();
        let h = |x, z| self.sample(p.x + x, p.y + z)[0];
        if f == Vec2::ZERO {
            return h(0, 0);
        }
        if f.x + f.y <= 1. {
            h(0, 0) * (1. - f.x - f.y) + h(1, 0) * f.x + h(0, 1) * f.y
        } else {
            h(1, 1) * (f.x + f.y - 1.) + h(1, 0) * (1. - f.y) + h(0, 1) * (1. - f.x)
        }
    }
    pub(super) fn world_resistance(&self, point: Vec2) -> f32 {
        let p = (point / STEP + Vec2::splat(0.5)).floor().as_ivec2();
        let c = self.stream.column(p);
        let [h, bed, marks] = self.sample(p.x, p.y);
        let strength = strength_at(h, c.native, c.strength, marks);
        1. - (1. - strength) * smooth(0., 0.19, h - bed)
    }
    pub(super) fn deposit_across_edge(&mut self, p: Vec2, volume: f32, radius: f32) {
        let lo = ((p - Vec2::splat(radius)) / STEP).ceil().as_ivec2();
        let hi = ((p + Vec2::splat(radius)) / STEP).floor().as_ivec2();
        let footprint = || {
            (lo.y..=hi.y).flat_map(move |z| {
                (lo.x..=hi.x).filter_map(move |x| {
                    let key = IVec2::new(x, z);
                    let weight = 1. - (key.as_vec2() * STEP - p).length() / radius;
                    (weight > 0.).then_some((key, weight))
                })
            })
        };
        let sum = footprint().map(|(_, w)| w).sum::<f32>();
        assert!(sum > 0.);
        for (key, w) in footprint() {
            let dh = volume * w / (sum * VOLUME);
            if let Some(k) = self.active(key) {
                self.cells[k][0] += dh;
                self.prints[k] = 0.;
            } else {
                let [h, bed, _] = self.sample(key.x, key.y);
                self.stream
                    .outside
                    .insert(key.to_array(), [h + dh, bed, 0.]);
            }
        }
        self.dirty = true;
        self.remaining = self.remaining.max(40);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::HALF;
    use glam::vec2;
    #[test]
    fn streaming_preserves_overlap_and_unloaded_edits() {
        let mut t = Terrain::new();
        let initial_mesh = t.mesh.vertices.as_ptr();
        let untouched = t.sample(4, -3);
        // Keep all three channels distinct. Bed changes alone also count.
        let west = IVec2::new(-144, 124);
        let k = t.active(west).unwrap();
        t.cells[k][1] -= 0.25;
        let edge = t.sample(west.x, west.y);
        t.deposit(vec2(1.25, 2.25), 0.17, 0.68);
        t.prints[(N / 2) * N + N / 2] = 0.72;
        let near = t.sample(10, 18);
        let first = t.edits();
        assert_eq!(
            first.iter().filter(|(p, _)| *p == west.to_array()).count(),
            1
        );
        for _ in 0..22 {
            t.follow(vec2(5., -4.9));
        }
        assert_eq!(t.origin, Vec2::ZERO);
        t.follow(vec2(5.01, -4.9));
        assert_eq!(t.origin, vec2(8., 0.));
        assert!(!t.stream.outside.is_empty());
        for pos in [
            vec2(13.1, -5.1),
            vec2(3.2, 0.),
            vec2(-7., 9.),
            vec2(-26., -8.),
            Vec2::ZERO,
        ] {
            t.follow(pos);
            assert!((pos - t.origin).abs().max_element() <= LIMIT);
            assert_eq!(t.sample(west.x, west.y), edge);
            assert_eq!(t.sample(4, -3), untouched);
            assert_eq!(t.sample(10, 18), near);
            assert_eq!(t.sample(0, 0)[2], 0.72);
            assert_eq!(t.edits(), first);
            let start = t.corner();
            for z in (0..SIDE).step_by(16) {
                for x in (0..SIDE).step_by(16) {
                    let k = (z * SIDE + x) as usize;
                    let c = Column::at(start + IVec2::new(x, z));
                    assert_eq!(
                        [
                            t.original[k],
                            t.original_bed[k],
                            t.strength[k],
                            t.native_surface[k]
                        ],
                        [c.height, c.bed, c.strength, c.native]
                    );
                }
            }
        }
        assert_eq!(t.mesh.vertices.as_ptr(), initial_mesh);
        assert!(t.stream.outside.is_empty());
    }
    #[test]
    fn deposits_cross_edges_and_reload_after_a_teleport() {
        let mut t = Terrain::new();
        let edge = vec2(HALF, 0.);
        t.deposit(edge, 0.43, 0.58);
        let edits = t.edits();
        let volume: f64 = edits
            .iter()
            .map(|&([x, z], [h, _, _])| {
                (h - Column::at(IVec2::new(x, z)).height) as f64 * VOLUME as f64
            })
            .sum();
        assert!((volume - 0.43).abs() < 0.00001);
        let checks = [edge, edge + vec2(0.032, 0.020), edge - vec2(0.025, 0.039)];
        let heights = checks.map(|p| t.height(p));
        let far = vec2(1408., -3112.);
        t.follow(far);
        assert_eq!(t.origin, far);
        assert_eq!(t.edits(), edits);
        t.deposit(far, 0.27, 0.46);
        // Use a level, deformable contact patch independent of the distant
        // site's geological profile.
        for (k, v) in t.brush(far, 2.5) {
            if v.y > 0.8 && v.y < 1.6 {
                t.cells[k] = [0., -0.8];
            }
        }
        t.tracks(far, Vec2::X, 0.);
        assert!(t.prints.iter().any(|&v| v > 0.));
        let hardness = t.resistance(far);
        let all = t.edits();
        assert!(all.len() > edits.len());
        assert!(all.windows(2).all(|pair| pair[0].0 < pair[1].0));
        let mut next = Terrain::new();
        next.restore(far, all.clone());
        assert_eq!(next.cells, t.cells);
        assert_eq!(next.prints, t.prints);
        assert_eq!(next.edits(), all);
        next.follow(vec2(16., 0.));
        for (p, h) in checks.into_iter().zip(heights) {
            assert!((next.height(p) - h).abs() < 0.00002);
        }
        assert_eq!(next.resistance(far), hardness);
        assert_eq!(next.edits(), all);
    }
}
