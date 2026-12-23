//! Sparse surface relief in the terrain batch. Anchors are exact field
//! samples. Only disturbed anchors expose their geometry (world.vert).
use super::{coord, hash, Mesh, Vertex, N};
use glam::{vec3, Vec3};
use std::f32::consts::TAU;

pub(super) fn seed(mesh: &mut Mesh) {
    for j in 3..N - 3 {
        for i in 3..N - 3 {
            let k = (j * N + i) as i32;
            if hash(k, 182) > 0.066 {
                continue;
            }
            let tint = vec3(coord(i), coord(j), 0.41 + 0.22 * hash(k, 211));
            let size = 0.044 + 0.094 * hash(k, 329).powi(2);
            let height = size * (0.35 + 0.37 * hash(k, 119));
            let angle = TAU * hash(k, 33);
            let base = mesh.vertices.len() as u32;
            // A crest and a jagged, embedded skirt. Positions are
            // offsets from the anchor encoded in the two first tint channels.
            mesh.vertices.push(Vertex {
                pos: vec3(0., height, 0.),
                normal: Vec3::Y,
                color: tint,
                material: 8.5,
            });
            for side in 0..5 {
                let a = angle + TAU * (side as f32 + 0.32 * hash(k, side)) / 5.;
                let (z, x) = a.sin_cos();
                let radial = vec3(x, 0., z);
                let rim = radial * size * (0.62 + 0.58 * hash(k, 10 + side));
                mesh.vertices.push(Vertex {
                    pos: rim - Vec3::Y * (0.012 + size * 0.12),
                    normal: (radial + Vec3::Y * 0.45).normalize(),
                    color: tint,
                    material: 8.5,
                });
                mesh.indices.extend([
                    base,
                    base + 1 + (side as u32 + 1) % 5,
                    base + 1 + side as u32,
                ]);
            }
        }
    }
}
