//! A reusable set of stitched rings samples a world-space toroidal height cache.
//! The innermost edge shares all 1280 positions with the 12.5 cm physics grid.
use super::{texture, Batch, Renderer, Trees};
use crate::{
    forest,
    mesh::{Mesh, Vertex},
    terrain::{self, Terrain},
};
use glam::{vec2, vec3, IVec2, Vec2, Vec3, Vec3Swizzles};
use glow::{self as gl, Context, HasContext, PixelUnpackData};

const SIDE: i32 = 512;
pub(super) struct Vista {
    centre: Option<IVec2>,
    texels: Vec<[f32; 4]>,
}

impl Vista {
    pub(super) fn invalidate(&mut self) {
        self.centre = None;
    }
    pub(super) unsafe fn new(ctx: &Context) -> Self {
        texture(ctx, 19, (SIDE, SIDE), gl::RGBA32F, None);
        for coord in [gl::TEXTURE_WRAP_S, gl::TEXTURE_WRAP_T] {
            ctx.tex_parameter_i32(gl::TEXTURE_2D, coord, gl::REPEAT as i32);
        }
        Self {
            centre: None,
            texels: vec![[0.; 4]; (SIDE * SIDE) as usize],
        }
    }
    fn update(&mut self, world: &Terrain, x: i32, z: i32) {
        let at = z.rem_euclid(SIDE) * SIDE + x.rem_euclid(SIDE);
        let [h, bed, tracks] = world.sample(x * 8, z * 8);
        self.texels[at as usize] = [
            h,
            terrain::green(x as f32, z as f32),
            terrain::smooth(0.24, 0.05, h - bed),
            tracks,
        ];
    }
    pub(super) unsafe fn follow(&mut self, ctx: &Context, world: &Terrain) -> bool {
        let c = world.origin.as_ivec2();
        if self.centre == Some(c) {
            return false;
        }
        let corner = c - IVec2::splat(SIDE / 2);
        // Only a new strip at the horizon and the previous fine patch can
        // change. The rest remain addressed by absolute coordinates modulo SIDE.
        for z in corner.y..corner.y + SIDE {
            let mut range = corner.x..corner.x + SIDE;
            if let Some(old) = self.centre {
                let left = old.x - SIDE / 2;
                if (old.y - SIDE / 2..old.y + SIDE / 2).contains(&z) {
                    if c.x < old.x {
                        range.end = range.end.min(left);
                    } else {
                        range.start = range.start.max(left + SIDE);
                    }
                }
            }
            for x in range {
                self.update(world, x, z);
            }
        }
        if let Some(old) = self.centre {
            if (old - c).abs().max_element() < SIDE / 2 - 21 {
                for z in old.y - 20..=old.y + 20 {
                    for x in old.x - 20..=old.x + 20 {
                        self.update(world, x, z);
                    }
                }
            }
        }
        ctx.active_texture(gl::TEXTURE0 + 19);
        ctx.tex_sub_image_2d(
            gl::TEXTURE_2D,
            0,
            0,
            0,
            SIDE,
            SIDE,
            gl::RGBA,
            gl::FLOAT,
            PixelUnpackData::Slice(Some(bytemuck::cast_slice(&self.texels))),
        );
        self.centre = Some(c);
        true
    }
}
pub(super) fn rings() -> Mesh {
    let mut m = Mesh::default();
    let mut last = None;
    let mut r = 20;
    while r <= 248 {
        let fine = r == 20;
        let step = if r < 48 {
            1
        } else if r < 104 {
            2
        } else {
            4
        };
        let count = if fine { 320 } else { 2 * r / step };
        let start = m.vertices.len() as u32;
        let d = r as f32;
        for side in 0..4 {
            for j in 0..=count {
                let u = 2. * d * j as f32 / count as f32 - d;
                let (x, z) = match side {
                    0 => (u, -d),
                    1 => (d, u),
                    2 => (-u, d),
                    _ => (-d, -u),
                };
                m.vertices.push(Vertex {
                    pos: vec3(x, 0., z),
                    normal: Vec3::Y,
                    color: Vec3::ZERO,
                    material: if fine { 5.25 } else { 5.0 },
                });
            }
            if let Some((prev, n)) = last {
                let a = prev + side * (n + 1);
                let b = start + side * (count + 1);
                let (mut i, mut j) = (0, 0);
                while i < n || j < count {
                    if j == count || (i < n && (i + 1) * count <= (j + 1) * n) {
                        m.indices.extend([a + i, a + i + 1, b + j]);
                        i += 1;
                    } else {
                        m.indices.extend([a + i, b + j + 1, b + j]);
                        j += 1;
                    }
                }
            }
        }
        last = Some((start, count));
        r += step;
    }
    m
}

impl Batch {
    unsafe fn dispose(self, ctx: &Context) {
        ctx.delete_buffer(self.ebo);
        ctx.delete_buffer(self.vbo);
        ctx.delete_vertex_array(self.vao);
    }
}
impl Renderer {
    pub(super) unsafe fn maintain_forest(
        &mut self,
        ctx: &Context,
        focus: Vec2,
        world: &Terrain,
        force: bool,
    ) {
        let cell = (focus / forest::TILE_SIZE).round().as_ivec2();
        if force || self.wood_cell != Some(cell) {
            self.wood_cell = Some(cell);
            let at = cell.as_vec2() * forest::TILE_SIZE;
            self.pending.clear();
            let mut i = 0;
            while i < self.trees.len() {
                let t = &mut self.trees[i];
                let d = t.center.xz().distance(at);
                if d > 221. {
                    let old = self.trees.swap_remove(i);
                    old.near.dispose(ctx);
                    old.far.dispose(ctx);
                    continue;
                }
                if t.detailed && d > 124. {
                    std::mem::replace(&mut t.near, Batch::new(ctx, &Mesh::default())).dispose(ctx);
                    t.detailed = false;
                }
                i += 1;
            }
            for z in -9..=9 {
                for x in -9..=9 {
                    let delta = vec2(x as f32, z as f32) * forest::TILE_SIZE;
                    let coord = cell + IVec2::new(x, z);
                    let d = delta.length();
                    if d > 206. {
                        continue;
                    }
                    let near = d < 102.;
                    if !self
                        .trees
                        .iter()
                        .any(|t| t.coord == coord && (!near || t.detailed))
                    {
                        self.pending.push((coord, near));
                    }
                }
            }
            self.pending
                .sort_unstable_by_key(|(p, _)| -(cell - *p).length_squared());
        }
        // Only the active simulation square can have new excavations.
        // On reset also check any cached tile that predates the new world.
        if world.dirty || force || !world.fallen.is_empty() {
            for t in &mut self.trees {
                if !force
                    && !t.tipped
                    && (t.center.xz() - world.origin).abs().max_element()
                        > terrain::HALF + forest::TILE_SIZE * 0.5
                {
                    continue;
                }
                if t.anchors.iter().any(|a| {
                    a.fall_changed(world) || ((world.dirty || force) && a.displaced(world))
                }) {
                    let tile = forest::tile(t.coord.x, t.coord.y, t.detailed, world);
                    t.tipped = tile.anchors.iter().any(forest::Anchor::tipped);
                    t.anchors = tile.anchors;
                    t.near.upload(ctx, &tile.near, false);
                    t.far.upload(ctx, &tile.far, false);
                }
            }
        }
        while let Some((coord, near)) = self.pending.pop() {
            let tile = forest::tile(coord.x, coord.y, near, world);
            if let Some(t) = self.trees.iter_mut().find(|t| t.coord == coord) {
                t.near.upload(ctx, &tile.near, false);
                t.far.upload(ctx, &tile.far, false);
                t.tipped = tile.anchors.iter().any(forest::Anchor::tipped);
                t.anchors = tile.anchors;
                t.detailed = true;
            } else {
                self.trees.push(Trees {
                    tipped: tile.anchors.iter().any(forest::Anchor::tipped),
                    anchors: tile.anchors,
                    coord,
                    detailed: near,
                    center: tile.center,
                    near: Batch::new(ctx, &tile.near),
                    far: Batch::new(ctx, &tile.far),
                });
            }
            if !force {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn stitched_rings_cover_the_annulus() {
        let m = super::rings();
        let mut area = 0f64;
        for tri in m.indices.as_chunks::<3>().0 {
            let [a, b, c] = tri.map(|k| m.vertices[k as usize].pos);
            let normal = (b - a).cross(c - a);
            assert!(normal.y > 0.);
            area += normal.y as f64 * 0.5;
        }
        assert!((area - 4. * (248. * 248. - 20. * 20.)).abs() < 0.1);
    }
}
