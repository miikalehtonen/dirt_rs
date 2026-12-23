//! Local ambient occlusion and paint wear for the excavator's static buffers.
//! Each moving group gets its own temporary occupancy map. No pose is baked in.
use crate::mesh::Mesh;
use glam::Vec3;
use std::mem::{offset_of, size_of};

#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct SurfaceVertex {
    pub pos: Vec3,
    normal: [i16; 3],
    shoe: [i16; 3],
    pub rgb: [u8; 3],
    pub kind: u8,
    pub occlusion: u8,
    pub wear: u8,
    part: u8,
    pad: u8,
}

const _: () = {
    assert!(size_of::<SurfaceVertex>() == 32);
    assert!(offset_of!(SurfaceVertex, pos) == 0);
    assert!(offset_of!(SurfaceVertex, normal) == 12);
    assert!(offset_of!(SurfaceVertex, shoe) == 18);
    assert!(offset_of!(SurfaceVertex, rgb) == 24);
    assert!(offset_of!(SurfaceVertex, kind) == 27);
    assert!(offset_of!(SurfaceVertex, occlusion) == 28);
    assert!(offset_of!(SurfaceVertex, wear) == 29);
    assert!(offset_of!(SurfaceVertex, part) == 30);
};

impl SurfaceVertex {
    fn normal(&self) -> Vec3 {
        Vec3::from_array(self.normal.map(|n| n as f32 / 32767.)).normalize()
    }
}
fn unorm(value: f32) -> u8 {
    (value * 255.).round() as u8
}

pub fn bake(mesh: &Mesh, part: usize) -> Vec<SurfaceVertex> {
    let mut packed: Vec<_> = mesh
        .vertices
        .iter()
        .map(|v| SurfaceVertex {
            pos: v.pos,
            normal: v.normal.to_array().map(|n| (32767. * n).round() as i16),
            shoe: [0; 3],
            rgb: v.color.to_array().map(unorm),
            kind: v.material as u8,
            occlusion: 0,
            wear: 0,
            part: part as u8,
            pad: 0,
        })
        .collect();

    // machine::build emits a straight run, arc and wheel at each track end.
    // Repeat one shoe's shading so wrapping by one pitch cannot reveal a seam.
    let repeats = match part {
        1 | 4 | 7 | 10 => 17,
        2 | 5 | 8 | 11 => 7,
        // Telescoping rods, stretching hoses and the transparent cab.
        20 | 22 | 24 | 25 | 26 | 28 => return packed,
        _ => 1,
    };
    if packed.is_empty() || mesh.indices.is_empty() {
        return packed;
    }
    let count = packed.len() / repeats;
    let faces = mesh.indices.len() / repeats;
    debug_assert_eq!(count * repeats, packed.len());
    debug_assert_eq!(faces * repeats, mesh.indices.len());
    let (piece, rest) = packed.split_at_mut(count);
    let indices = &mesh.indices[..faces];
    shade(piece, indices);
    bevels(piece, indices);
    if repeats > 1 {
        // Rebase the first shoe to its own frame. Keep the track path index
        // in the third short, with zero reserved for non-chain vertices.
        let (side, arc, start) = match part {
            1 | 7 => (-1., false, 24),
            2 | 8 => (-1., true, 41),
            4 | 10 => (1., false, 0),
            5 | 11 => (1., true, 17),
            _ => unreachable!(),
        };
        let inv = crate::machine::shoe_frame(side, arc, 0).inverse();
        for v in piece.iter_mut() {
            let q = inv.transform_point3(v.pos);
            v.shoe = [
                ((q.x + 0.37 * q.y) * 16384.).round() as i16,
                ((q.z + 0.65 * q.y) * 16384.).round() as i16,
                start + 1,
            ];
        }
        for (j, shoe) in rest.chunks_exact_mut(count).enumerate() {
            for (dst, src) in shoe.iter_mut().zip(piece.iter()) {
                dst.occlusion = src.occlusion;
                dst.wear = src.wear;
                dst.shoe = src.shoe;
                dst.shoe[2] += j as i16 + 1;
            }
        }
    }
    packed
}

// Grid coordinates are in 11 mm cells. The empty border fits the entire
// hemisphere probe, including its initial normal offset.
const SCALE: f32 = 1. / 0.011;
const BORDER: f32 = 12.;
struct Grid {
    bits: Vec<u64>,
    row: usize,
    slice: usize,
    origin: Vec3,
}

impl Grid {
    fn new(vertices: &[SurfaceVertex]) -> Self {
        let mut min = vertices[0].pos;
        let mut max = min;
        for v in vertices {
            min = min.min(v.pos);
            max = max.max(v.pos);
        }
        let dim = ((max - min) * SCALE + Vec3::splat(2. * BORDER + 1.)).as_uvec3();
        let row = dim.x as usize;
        let slice = row * dim.y as usize;
        Self {
            bits: vec![0; (slice * dim.z as usize).div_ceil(64)],
            row,
            slice,
            origin: Vec3::splat(BORDER) - min * SCALE,
        }
    }

    #[inline]
    fn index(&self, p: Vec3) -> usize {
        let q = p.as_uvec3();
        q.x as usize + self.row * q.y as usize + self.slice * q.z as usize
    }

    // Sweep parallel to the longest edge. Sampling by altitude keeps the
    // work proportional to surface area even on long, thin bevel triangles.
    fn triangle(&mut self, a: Vec3, b: Vec3, c: Vec3, lengths: [f32; 3]) {
        let [ab, bc, ca] = lengths;
        let (a, b, c) = if bc > ab && bc >= ca {
            (b, c, a)
        } else if ca > ab && ca > bc {
            (c, a, b)
        } else {
            (a, b, c)
        };
        let base = (b - a) * SCALE;
        let side = (a - c) * SCALE;
        let apex = c * SCALE + self.origin;
        let width = base.length();
        let height = base.cross(side).length() / width;
        let rows = (height * 1.35).ceil().max(1.) as u32;
        for j in 0..=rows {
            let t = j as f32 / rows as f32;
            let steps = (width * t * 1.35).ceil().max(1.) as u32;
            let delta = base * (t / steps as f32);
            let start = apex + t * side;
            for i in 0..=steps {
                let bit = self.index(start + i as f32 * delta);
                self.bits[bit >> 6] |= 1 << (bit & 63);
            }
        }
    }

    #[inline]
    fn ray(&self, origin: Vec3, direction: Vec3) -> f32 {
        let mut p = origin + 1.375 * direction;
        for k in 0..9 {
            let bit = self.index(p);
            if self.bits[bit >> 6] & (1 << (bit & 63)) != 0 {
                let proximity = 1. - k as f32 / 9.;
                return proximity * proximity;
            }
            p += direction;
        }
        0.
    }

    fn obscured(&self, v: &SurfaceVertex) -> f32 {
        let n = v.normal();
        let u = n.any_orthonormal_vector();
        let w = n.cross(u);
        // Two rings at the midpoints of equal-area annuli on the projected
        // disk. Even the grazing probes start over a voxel diagonal away
        // from the tangent plane to avoid darkening flat faces.
        let p = self.origin + v.pos * SCALE + 1.125 * n;
        let mut sum = 0.;
        for axis in [u, w, -u, -w] {
            sum += self.ray(p, 0.8660254 * n + 0.5 * axis);
            sum += self.ray(p, 0.5 * n + 0.61237246 * (axis + n.cross(axis)));
        }
        sum * 0.125
    }
}

fn shade(vertices: &mut [SurfaceVertex], indices: &[u32]) {
    let mut grid = Grid::new(vertices);
    let mut span = vec![0.0_f32; vertices.len()];
    for &[i, j, k] in indices.as_chunks::<3>().0 {
        let ids = [i as usize, j as usize, k as usize];
        let [a, b, c] = ids.map(|id| vertices[id].pos);
        let edges = [
            a.distance_squared(b),
            b.distance_squared(c),
            c.distance_squared(a),
        ];
        let longest = edges[0].max(edges[1]).max(edges[2]);
        for id in ids {
            span[id] = span[id].max(longest);
        }
        if vertices[i as usize].kind != 3 {
            grid.triangle(a, b, c, edges);
        }
    }
    // Coarse faces lack interior vertices. A dark contact at one corner
    // would otherwise smear across the whole side of the boom or cab.
    const LIMIT_SQ: f32 = 0.18 * 0.18;
    for (v, length_sq) in vertices.iter_mut().zip(span) {
        if matches!(v.kind, 3 | 4 | 9 | 10 | 11) || length_sq > 1. {
            continue;
        }
        let weight = LIMIT_SQ / (LIMIT_SQ + length_sq);
        v.occlusion = unorm(0.55 * weight * grid.obscured(v));
    }
}

fn bevels(vertices: &mut [SurfaceVertex], indices: &[u32]) {
    // Part::plate emits an edge wall then two rolled, split-normal quads.
    // Require both shared edges and the 45 degree turn. Cap vertices remain
    // untouched, even when every cap vertex lies on the outer perimeter.
    for run in indices.windows(18).step_by(3) {
        let i = run[0] as usize;
        if !matches!(vertices[i].kind, 0 | 7) || i + 12 > vertices.len() {
            continue;
        }
        if !run.as_chunks::<6>().0.iter().enumerate().all(|(j, q)| {
            let a = (i + j * 4) as u32;
            *q == [a, a + 1, a + 2, a, a + 2, a + 3]
        }) {
            continue;
        }
        let face = &mut vertices[i..i + 12];
        if face[3].pos != face[4].pos
            || face[2].pos != face[5].pos
            || face[1].pos != face[8].pos
            || face[0].pos != face[9].pos
        {
            continue;
        }
        for j in [4, 8] {
            let cosine = face[0].normal().dot(face[j].normal());
            if !(0.68..=0.74).contains(&cosine) {
                continue;
            }
            let inset = (face[j].pos - face[j + 3].pos).dot(face[0].normal());
            if inset > 0. && inset <= 0.045 {
                let strength = 0.55 * (0.012 / inset).min(1.);
                for v in &mut face[j..j + 2] {
                    v.wear = unorm(strength * (1. - v.occlusion as f32 / 255.));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn packed_mesh_retains_materials_and_local_masks() {
        let machine = crate::machine::build();
        let start = std::time::Instant::now();
        let mut kinds = [0_usize; 13];
        let (mut shaded, mut worn, mut count) = (0, 0, 0);
        for (i, mesh) in machine.parts.iter().enumerate() {
            let baked = bake(mesh, i);
            assert_eq!(baked.len(), mesh.vertices.len());
            count += baked.len();
            for (p, s) in baked.iter().zip(&mesh.vertices) {
                assert_eq!(p.pos, s.pos);
                assert!(s.normal.distance(p.normal()) < 0.00005);
                assert!((0..=48).contains(&p.shoe[2]));
                assert_eq!(p.part as usize, i);
                assert_eq!(p.kind as f32, s.material);
                assert!(
                    (Vec3::from_array(p.rgb.map(|n| n as f32 / 255.)) - s.color)
                        .abs()
                        .max_element()
                        < 0.002
                );
                kinds[p.kind as usize] += 1;
                if p.occlusion != 0 {
                    shaded += 1;
                    assert!(!matches!(p.kind, 3 | 4 | 9 | 10 | 11));
                }
                if p.wear != 0 {
                    worn += 1;
                    assert!(matches!(p.kind, 0 | 7));
                }
            }
        }
        eprintln!("Mesh bake and validation {:?} on {count} vertices, {shaded} shaded, {worn} worn, materials {kinds:?}",start.elapsed());
        assert!(kinds.iter().all(|n| *n > 0) && shaded > 0 && worn > 0);
    }
    #[test]
    fn weathering_repeats_identically() {
        let start = std::time::Instant::now();
        let map = crate::patina::map();
        eprintln!("Generated patina in {:?}", start.elapsed());
        assert_eq!(map.len(), 1024 * 1024 * 4);
        assert_eq!(map, crate::patina::map());
    }
}
