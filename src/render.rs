use crate::{details, forest, game::Game, machine, mesh::Mesh, window::Window};
use glam::{vec3, IVec2, Mat4, Vec3, Vec3Swizzles};
#[path = "vista.rs"]
mod vista;
use glow::{
    self as gl, Context, HasContext, NativeFramebuffer, NativeProgram, NativeTexture,
    NativeUniformLocation, PixelUnpackData,
};
use std::mem::size_of;
#[path = "reflections.rs"]
mod reflections;
use reflections::Probe;

pub struct Batch {
    vao: gl::NativeVertexArray,
    vbo: gl::NativeBuffer,
    ebo: gl::NativeBuffer,
    count: i32,
    index_type: u32,
}
impl Batch {
    unsafe fn allocate(ctx: &Context) -> Self {
        let vao = ctx.create_vertex_array().unwrap();
        ctx.bind_vertex_array(Some(vao));
        let vbo = ctx.create_buffer().unwrap();
        ctx.bind_buffer(gl::ARRAY_BUFFER, Some(vbo));
        let ebo = ctx.create_buffer().unwrap();
        ctx.bind_buffer(gl::ELEMENT_ARRAY_BUFFER, Some(ebo));
        Self {
            vao,
            vbo,
            ebo,
            count: 0,
            index_type: gl::UNSIGNED_INT,
        }
    }
    unsafe fn machine(ctx: &Context, mesh: &Mesh, part: usize) -> Self {
        let mut batch = Self::allocate(ctx);
        let packed = crate::surface::bake(mesh, part);
        let stride = size_of::<crate::surface::SurfaceVertex>() as i32;
        // Position, normal, sRGB, then material ID and two independent masks.
        for (i, offset, ty, normalized) in [
            (0, 0, gl::FLOAT, false),
            (1, 12, gl::SHORT, true),
            (4, 18, gl::SHORT, false),
            (2, 24, gl::UNSIGNED_BYTE, true),
            (3, 27, gl::UNSIGNED_BYTE, false),
        ] {
            ctx.enable_vertex_attrib_array(i);
            ctx.vertex_attrib_pointer_f32(
                i,
                if i == 3 { 4 } else { 3 },
                ty,
                normalized,
                stride,
                offset,
            );
        }
        ctx.buffer_data_u8_slice(
            gl::ARRAY_BUFFER,
            bytemuck::cast_slice(&packed),
            gl::STATIC_DRAW,
        );
        let indices: Vec<_> = mesh
            .indices
            .iter()
            .map(|&i| u16::try_from(i).expect("machine part index"))
            .collect();
        batch.index_type = gl::UNSIGNED_SHORT;
        ctx.buffer_data_u8_slice(
            gl::ELEMENT_ARRAY_BUFFER,
            bytemuck::cast_slice(&indices),
            gl::STATIC_DRAW,
        );
        batch.count = mesh.indices.len() as i32;
        batch
    }
    pub unsafe fn new(ctx: &Context, m: &Mesh) -> Self {
        let mut b = Self::allocate(ctx);
        for (i, k) in [3, 3, 3, 1].into_iter().enumerate() {
            ctx.enable_vertex_attrib_array(i as u32);
            ctx.vertex_attrib_pointer_f32(
                i as u32,
                k,
                gl::FLOAT,
                false,
                size_of::<crate::mesh::Vertex>() as i32,
                12 * i as i32,
            );
        }
        b.upload(ctx, m, false);
        b
    }
    pub unsafe fn upload(&mut self, ctx: &Context, m: &Mesh, streaming: bool) {
        self.count = m.indices.len() as i32;
        if self.count == 0 {
            return;
        }
        let usage = if streaming {
            gl::STREAM_DRAW
        } else {
            gl::STATIC_DRAW
        };
        ctx.bind_vertex_array(Some(self.vao));
        ctx.bind_buffer(gl::ARRAY_BUFFER, Some(self.vbo));
        ctx.buffer_data_u8_slice(gl::ARRAY_BUFFER, bytemuck::cast_slice(&m.vertices), usage);
        ctx.bind_buffer(gl::ELEMENT_ARRAY_BUFFER, Some(self.ebo));
        ctx.buffer_data_u8_slice(
            gl::ELEMENT_ARRAY_BUFFER,
            bytemuck::cast_slice(&m.indices),
            usage,
        );
    }
    pub unsafe fn draw(&self, ctx: &Context) {
        if self.count == 0 {
            return;
        }
        ctx.bind_vertex_array(Some(self.vao));
        ctx.draw_elements(gl::TRIANGLES, self.count, self.index_type, 0);
    }
}
pub unsafe fn program(ctx: &Context, vs: &str, fs: &str) -> NativeProgram {
    let p = ctx.create_program().unwrap();
    for (kind, src) in [(gl::VERTEX_SHADER, vs), (gl::FRAGMENT_SHADER, fs)] {
        let s = ctx.create_shader(kind).unwrap();
        ctx.shader_source(s, src);
        ctx.compile_shader(s);
        assert!(
            ctx.get_shader_compile_status(s),
            "GLSL: {}",
            ctx.get_shader_info_log(s)
        );
        ctx.attach_shader(p, s);
        ctx.delete_shader(s);
    }
    ctx.link_program(p);
    assert!(
        ctx.get_program_link_status(p),
        "Link: {}",
        ctx.get_program_info_log(p)
    );
    p
}
unsafe fn bind(ctx: &Context, idx: u32, t: NativeTexture) {
    ctx.active_texture(gl::TEXTURE0 + idx);
    ctx.bind_texture(gl::TEXTURE_2D, Some(t));
}
pub unsafe fn texture(
    ctx: &Context,
    unit: u32,
    dim: (i32, i32),
    format: u32,
    data: Option<&[u8]>,
) -> NativeTexture {
    let t = ctx.create_texture().unwrap();
    bind(ctx, unit, t);
    let (external, kind) = match format {
        gl::DEPTH_COMPONENT24 => (gl::DEPTH_COMPONENT, gl::UNSIGNED_INT),
        gl::RGB16F => (gl::RGB, gl::FLOAT),
        gl::RGB8 => (gl::RGB, gl::UNSIGNED_BYTE),
        gl::R8 => (gl::RED, gl::UNSIGNED_BYTE),
        _ => (gl::RGBA, gl::UNSIGNED_BYTE),
    };
    ctx.tex_image_2d(
        gl::TEXTURE_2D,
        0,
        format as i32,
        dim.0,
        dim.1,
        0,
        external,
        kind,
        PixelUnpackData::Slice(data),
    );
    let repeat = data.is_some() && ![9, 10, 15].contains(&unit);
    let mode = if repeat {
        gl::REPEAT
    } else {
        gl::CLAMP_TO_EDGE
    };
    let mip = data.is_some() && unit != 15;
    let filter = if format == gl::DEPTH_COMPONENT24 && unit != 0 {
        gl::NEAREST
    } else {
        gl::LINEAR
    };
    for (key, value) in [
        (gl::TEXTURE_WRAP_S, mode),
        (gl::TEXTURE_WRAP_T, mode),
        (gl::TEXTURE_MAG_FILTER, filter),
        (
            gl::TEXTURE_MIN_FILTER,
            if mip {
                gl::LINEAR_MIPMAP_LINEAR
            } else {
                filter
            },
        ),
    ] {
        ctx.tex_parameter_i32(gl::TEXTURE_2D, key, value as i32);
    }
    if mip {
        ctx.generate_mipmap(gl::TEXTURE_2D);
        if ctx
            .supported_extensions()
            .contains("GL_EXT_texture_filter_anisotropic")
            && repeat
            && unit != 1
        {
            ctx.tex_parameter_f32(gl::TEXTURE_2D, 0x84FE, 4.);
        }
    }
    t
}
unsafe fn textures(ctx: &Context) -> NativeTexture {
    let img = image::load_from_memory(include_bytes!(
        "../assets/kloofendal_48d_partly_cloudy_puresky.hdr"
    ))
    .unwrap()
    .into_rgb32f();
    let (w, h) = img.dimensions();
    let mut floats = img.into_raw();
    for x in &mut floats {
        *x = x.min(48.);
    }
    let sky = texture(
        ctx,
        1,
        (w as i32, h as i32),
        gl::RGB16F,
        Some(bytemuck::cast_slice(&floats)),
    );
    let files: [(u32, &[u8]); 11] = [
        (2, include_bytes!("../assets/gravelly_sand_diff.jpg")),
        (3, include_bytes!("../assets/gravelly_sand_nor_gl.jpg")),
        (4, include_bytes!("../assets/leafy_grass_diff.jpg")),
        (5, include_bytes!("../assets/leafy_grass_nor_gl.jpg")),
        (6, include_bytes!("../assets/rock_face_03_Diffuse.jpg")),
        (7, include_bytes!("../assets/rock_face_03_nor_gl.jpg")),
        (8, include_bytes!("../assets/pine_bark_diff.jpg")),
        (11, include_bytes!("../assets/brown_mud_03_Diffuse.jpg")),
        (12, include_bytes!("../assets/brown_mud_03_nor_gl.jpg")),
        (13, include_bytes!("../assets/rock_face_03_arm.jpg")),
        (14, include_bytes!("../assets/brown_mud_03_arm.jpg")),
    ];
    for (i, d) in files {
        let img = image::load_from_memory(d).unwrap().into_rgb8();
        let (w, h) = img.dimensions();
        texture(ctx, i, (w as i32, h as i32), gl::RGB8, Some(&img));
    }
    for (i, b) in forest::textures().iter().enumerate() {
        texture(ctx, 9 + i as u32, (512, 512), gl::RGBA8, Some(b));
    }
    let relief: &[u8; 1024 * 1024 * 3] = include_bytes!("../assets/ground_relief.rgb");
    texture(ctx, 20, (1024, 1024), gl::RGB8, Some(relief));
    sky
}
struct Surface {
    fb: NativeFramebuffer,
    depth: NativeTexture,
    color: Option<NativeTexture>,
}
impl Surface {
    unsafe fn new(ctx: &Context, w: i32, h: i32, shadow: bool) -> Self {
        let fb = ctx.create_framebuffer().unwrap();
        ctx.bind_framebuffer(gl::FRAMEBUFFER, Some(fb));
        let depth = texture(
            ctx,
            if shadow { 0 } else { 1 },
            (w, h),
            gl::DEPTH_COMPONENT24,
            None,
        );
        ctx.framebuffer_texture_2d(
            gl::FRAMEBUFFER,
            gl::DEPTH_ATTACHMENT,
            gl::TEXTURE_2D,
            Some(depth),
            0,
        );
        let color = if shadow {
            ctx.tex_parameter_i32(
                gl::TEXTURE_2D,
                gl::TEXTURE_COMPARE_MODE,
                gl::COMPARE_REF_TO_TEXTURE as i32,
            );
            ctx.draw_buffer(gl::NONE);
            ctx.read_buffer(gl::NONE);
            None
        } else {
            let t = texture(ctx, 0, (w, h), gl::RGBA8, None);
            ctx.framebuffer_texture_2d(
                gl::FRAMEBUFFER,
                gl::COLOR_ATTACHMENT0,
                gl::TEXTURE_2D,
                Some(t),
                0,
            );
            Some(t)
        };
        assert_eq!(
            ctx.check_framebuffer_status(gl::FRAMEBUFFER),
            gl::FRAMEBUFFER_COMPLETE
        );
        ctx.bind_framebuffer(gl::FRAMEBUFFER, None);
        Self { fb, depth, color }
    }
}
#[derive(Clone, Copy)]
pub struct Camera {
    pub angle: f32,
    pub elevation: f32,
    pub distance: f32,
    pub mode: i32,
}
impl Default for Camera {
    fn default() -> Self {
        Self {
            angle: 0.58,
            elevation: 0.12,
            distance: 14.65,
            mode: 0,
        }
    }
}
impl Camera {
    fn view(&self, g: &Game, aspect: f32) -> (Vec3, Mat4, Vec3, f32) {
        if let Some(at) = g.walker {
            let eye = vec3(at.x, g.ground.height(at) + 1.68, at.y);
            let (s, c) = g.look.sin_cos();
            let (y, d) = (-self.elevation).sin_cos();
            let dir = vec3(c * d, y, s * d);
            let view = Mat4::look_at_rh(eye, eye + dir, Vec3::Y);
            return (
                eye,
                Mat4::perspective_rh_gl(64_f32.to_radians(), aspect, 0.065, 285.) * view,
                dir,
                0.,
            );
        }
        let chassis = if g.dozer_active { g.dozer.body } else { g.body };
        let house = if g.dozer_active {
            g.dozer.body
        } else {
            g.head()
        };
        if self.mode == 3 {
            let eye = house.transform_point3(if g.dozer_active {
                crate::dozer::EYE
            } else {
                vec3(0.52, 2.61, -0.925)
            });
            let (s, c) = (self.angle - 0.58 + 0.12).sin_cos();
            let (y, d) = (-self.elevation).sin_cos();
            let dir = house.transform_vector3(vec3(c * d, y, s * d));
            let view = Mat4::look_at_rh(eye, eye + dir, Vec3::Y);
            let fov = (64. * self.distance / 14.65).clamp(35., 80.);
            return (
                eye,
                Mat4::perspective_rh_gl(fov.to_radians(), aspect, 0.08, 285.) * view,
                dir,
                0.,
            );
        }
        let dir = house.transform_vector3(Vec3::X);
        let center = chassis.transform_point3(Vec3::Y * 2.15);
        let mut target = center + dir * if g.dozer_active { 1.05 } else { 2.13 };
        let mut dist = self.distance;
        let yaw = if g.dozer_active { g.dozer.yaw } else { g.yaw };
        let mut angle = self.angle - yaw;
        if self.mode == 1 {
            target = if g.dozer_active {
                g.dozer.blade().w_axis.truncate()
            } else {
                g.tip()
            } + Vec3::Y * 0.42;
            dist *= 0.57;
            if !g.dozer_active {
                angle -= g.slew;
            }
        }
        if self.mode == 2 {
            target = center;
            dist *= 1.32;
        }
        if self.mode == 4 {
            // Dedicated running gear detail in the offline capture sequence.
            target = if g.dozer_active {
                chassis.transform_point3(vec3(-0.88, 0.10, -1.15))
            } else {
                chassis.transform_point3(Vec3::Y * 0.88)
            };
        }
        let (s, c) = angle.sin_cos();
        let (h, v) = self.elevation.sin_cos();
        let mut eye = target + vec3(s * v, h, -c * v) * dist;
        // Lift the orbit camera above intervening banks as well as the
        // ground at its endpoint. The working edge may itself be buried.
        let steps = (target.xz().distance(eye.xz()) / 0.25).ceil().max(1.) as usize;
        for i in (steps / 5 + 1)..=steps {
            let t = i as f32 / steps as f32;
            let p = target.xz().lerp(eye.xz(), t);
            let floor = g.ground.height(p);
            let clearance = if self.mode == 1 { 0.65 } else { 1.15 };
            eye.y = eye.y.max(target.y + (floor - target.y) / t + clearance);
        }
        let view = Mat4::look_at_rh(eye, target, Vec3::Y);
        let projection = Mat4::perspective_rh_gl(36f32.to_radians(), aspect, 0.08, 285.);
        (
            eye,
            projection * view,
            (target - eye).normalize(),
            eye.distance(target),
        )
    }
}
struct Pipeline {
    p: NativeProgram,
    model: Option<NativeUniformLocation>,
}
impl Pipeline {
    unsafe fn new(ctx: &Context, vs: &str, fs: &str) -> Self {
        let p = program(ctx, vs, fs);
        Self {
            p,
            model: ctx.get_uniform_location(p, "model"),
        }
    }
    unsafe fn transform(&self, ctx: &Context, m: Mat4) {
        ctx.uniform_matrix_4_f32_slice(self.model.as_ref(), false, &m.to_cols_array());
    }
}
struct Trees {
    tipped: bool,
    anchors: Vec<forest::Anchor>,
    coord: IVec2,
    detailed: bool,
    center: Vec3,
    near: Batch,
    far: Batch,
}
pub struct Renderer {
    world: Pipeline,
    shadow: Pipeline,
    finish: Pipeline,
    solid_depth: Pipeline,
    probe: Probe,
    sky: NativeProgram,
    post: NativeProgram,
    frame: Surface,
    map: Surface,
    msaa: NativeFramebuffer,
    pub smooth: bool,
    panorama: NativeTexture,
    pieces: Vec<Batch>,
    bulldozer: Vec<Batch>,
    vista: vista::Vista,
    pending: Vec<(IVec2, bool)>,
    wood_cell: Option<IVec2>,
    terrain: Batch,
    outer: Batch,
    trees: Vec<Trees>,
    props: Batch,
    fields: Vec<[f32; 4]>,
    stones: Batch,
    active: Batch,
    dust: Batch,
    empty: gl::NativeVertexArray,
}
const SHADOW: i32 = 2048;
unsafe fn mat(ctx: &Context, p: NativeProgram, name: &str, m: Mat4) {
    ctx.uniform_matrix_4_f32_slice(
        ctx.get_uniform_location(p, name).as_ref(),
        false,
        &m.to_cols_array(),
    );
}
unsafe fn vec(ctx: &Context, p: NativeProgram, name: &str, v: Vec3) {
    ctx.uniform_3_f32(ctx.get_uniform_location(p, name).as_ref(), v.x, v.y, v.z);
}
impl Renderer {
    pub fn reset_world(&mut self) {
        self.vista.invalidate();
        self.wood_cell = None;
    }
    pub unsafe fn new(w: &Window, g: &Game) -> Self {
        let ctx = &w.gl;
        let world = Pipeline::new(ctx, include_str!("world.vert"), include_str!("world.frag"));
        ctx.use_program(Some(world.p));
        ctx.uniform_2_f32(
            ctx.get_uniform_location(world.p, "trackOffsets").as_ref(),
            machine::AXLE,
            machine::TRACK_Z,
        );
        let shadow = Pipeline::new(ctx, include_str!("world.vert"), include_str!("shadow.frag"));
        let finish = Pipeline::new(
            ctx,
            include_str!("machine.vert"),
            include_str!("machine.frag"),
        );
        ctx.use_program(Some(finish.p));
        ctx.uniform_2_f32(
            ctx.get_uniform_location(finish.p, "armLength").as_ref(),
            machine::BOOM,
            machine::STICK,
        );
        let solid_depth = Pipeline::new(
            ctx,
            include_str!("machine.vert"),
            "#version 430 core\nvoid main(){}",
        );
        let sky = program(ctx, include_str!("screen.vert"), include_str!("sky.frag"));
        let post = program(ctx, include_str!("screen.vert"), include_str!("post.frag"));
        let frame = Surface::new(ctx, w.width, w.height, false);
        let map = Surface::new(ctx, SHADOW, SHADOW, true);
        let msaa = ctx.create_framebuffer().unwrap();
        ctx.bind_framebuffer(gl::FRAMEBUFFER, Some(msaa));
        for (point, fmt) in [
            (gl::COLOR_ATTACHMENT0, gl::RGBA8),
            (gl::DEPTH_ATTACHMENT, gl::DEPTH_COMPONENT24),
        ] {
            let b = ctx.create_renderbuffer().unwrap();
            ctx.bind_renderbuffer(gl::RENDERBUFFER, Some(b));
            ctx.renderbuffer_storage_multisample(gl::RENDERBUFFER, 4, fmt, w.width, w.height);
            ctx.framebuffer_renderbuffer(gl::FRAMEBUFFER, point, gl::RENDERBUFFER, Some(b));
        }
        assert_eq!(
            ctx.check_framebuffer_status(gl::FRAMEBUFFER),
            gl::FRAMEBUFFER_COMPLETE
        );
        ctx.bind_framebuffer(gl::FRAMEBUFFER, None);
        let panorama = textures(ctx);
        let n = crate::terrain::N as i32;
        texture(ctx, 16, (n, n), gl::RGBA32F, None);
        let fields = vec![[0.; 4]; (n * n) as usize];
        // Release the full-precision CPU meshes as soon as the compact VAOs are built.
        let pieces = machine::build()
            .parts
            .iter()
            .enumerate()
            .map(|(i, m)| Batch::machine(ctx, m, i))
            .collect();
        texture(
            ctx,
            17,
            (1024, 1024),
            gl::RGBA8,
            Some(&crate::patina::map()),
        );
        let probe = Probe::new(ctx);
        let terrain = Batch::new(ctx, &g.ground.mesh);
        let outer = Batch::new(ctx, &vista::rings());
        let bulldozer = crate::dozer::build()
            .iter()
            .enumerate()
            .map(|(i, m)| Batch::machine(ctx, m, 32 + i))
            .collect();
        let vista = vista::Vista::new(ctx);
        let trees = Vec::new();
        let props = Batch::new(ctx, &crate::site::build());
        let rubble = details::rubble();
        let stones = Batch::new(ctx, &rubble);
        let active = Batch::new(ctx, &Mesh::default());
        let dust = Batch::new(ctx, &Mesh::default());
        let empty = ctx.create_vertex_array().unwrap();
        assert_eq!(ctx.get_error(), gl::NO_ERROR, "OpenGL resources");
        Self {
            world,
            shadow,
            finish,
            solid_depth,
            probe,
            sky,
            post,
            frame,
            map,
            msaa,
            smooth: false,
            panorama,
            pieces,
            bulldozer,
            vista,
            pending: Vec::new(),
            wood_cell: None,
            terrain,
            outer,
            trees,
            props,
            fields,
            stones,
            active,
            dust,
            empty,
        }
    }
    pub unsafe fn draw(&mut self, w: &Window, g: &mut Game, camera: Camera) {
        let ctx = &w.gl;
        let aspect = w.width as f32 / w.height as f32;
        let (eye, vp, forward, target_distance) = camera.view(g, aspect);
        let sun = vec3(0.35, 0.742, -0.572).normalize();
        let at = g.focus();
        let center = vec3(at.x.round(), g.ground.height(at).round() + 1., at.y.round());
        let cold = self.wood_cell.is_none();
        self.maintain_forest(ctx, at, &g.ground, cold);
        if self.vista.follow(ctx, &g.ground) {
            for p in [self.world.p, self.shadow.p] {
                ctx.use_program(Some(p));
                ctx.uniform_2_f32(
                    ctx.get_uniform_location(p, "origin").as_ref(),
                    g.ground.origin.x,
                    g.ground.origin.y,
                );
            }
        }
        let light = Mat4::orthographic_rh_gl(-22., 22., -22., 22., 1., 95.)
            * Mat4::look_at_rh(center + sun * 50., center, Vec3::Y);
        let transforms = machine::transforms(g.pose, g.slew, g.travel, g.turn_distance, g.tilt);
        let d = &g.dozer;
        let tracks = machine::transforms(g.pose, 0., d.travel, d.turn_distance, 0.);
        let dozer = crate::dozer::transforms(d.lift, d.tilt, d.angle);
        let near_hoe = g.pos.distance(at) < 172.;
        let near_blade = d.pos.distance(at) < 172.;
        let (active, dust) = details::live(g, eye);
        self.active.upload(ctx, &active, true);
        self.dust.upload(ctx, &dust, true);
        if g.ground.dirty {
            // Static grid, rubble and grass meshes all read the same displacement field.
            let t = &g.ground;
            for (((dst, &[h, bed]), &tracks), &base) in self
                .fields
                .iter_mut()
                .zip(&t.cells)
                .zip(&t.prints)
                .zip(&t.original)
            {
                *dst = [h, bed, tracks, h - base];
            }
            ctx.active_texture(gl::TEXTURE0 + 16);
            let n = crate::terrain::N as i32;
            ctx.tex_sub_image_2d(
                gl::TEXTURE_2D,
                0,
                0,
                0,
                n,
                n,
                gl::RGBA,
                gl::FLOAT,
                PixelUnpackData::Slice(Some(bytemuck::cast_slice(&self.fields))),
            );
            g.ground.dirty = false;
        }
        ctx.enable(gl::DEPTH_TEST);
        ctx.depth_func(gl::LESS);
        ctx.disable(gl::BLEND);
        ctx.depth_mask(true);
        ctx.blend_func(gl::SRC_ALPHA, gl::ONE_MINUS_SRC_ALPHA);
        for shadow in [true, false] {
            if !shadow {
                self.update_reflections(ctx, g, sun, light);
            }
            let pipeline = if shadow { &self.shadow } else { &self.world };
            let p = pipeline.p;
            if shadow {
                ctx.bind_framebuffer(gl::FRAMEBUFFER, Some(self.map.fb));
                ctx.viewport(0, 0, SHADOW, SHADOW);
            } else {
                ctx.bind_framebuffer(
                    gl::FRAMEBUFFER,
                    Some(if self.smooth {
                        self.msaa
                    } else {
                        self.frame.fb
                    }),
                );
                ctx.viewport(0, 0, w.width, w.height);
                bind(ctx, 0, self.map.depth);
                bind(ctx, 1, self.panorama);
            }
            ctx.clear(gl::DEPTH_BUFFER_BIT);
            ctx.use_program(Some(p));
            mat(ctx, p, "vp", if shadow { light } else { vp });
            ctx.uniform_1_f32(
                ctx.get_uniform_location(p, "stepSize").as_ref(),
                crate::terrain::STEP,
            );
            ctx.uniform_1_f32(ctx.get_uniform_location(p, "time").as_ref(), g.elapsed);
            if !shadow {
                mat(ctx, p, "lightVP", light);
                mat(
                    ctx,
                    p,
                    "toChassis",
                    if g.dozer_active { d.body } else { g.body }.inverse(),
                );
                vec(ctx, p, "eye", eye);
                vec(ctx, p, "viewDirection", forward);
                ctx.uniform_1_f32(
                    ctx.get_uniform_location(p, "clearDistance").as_ref(),
                    target_distance,
                );
                vec(ctx, p, "sun", sun);
            }
            let metal = if shadow {
                &self.solid_depth
            } else {
                &self.finish
            };
            ctx.use_program(Some(metal.p));
            mat(ctx, metal.p, "vp", if shadow { light } else { vp });
            if !shadow {
                mat(ctx, metal.p, "lightVP", light);
                vec(ctx, metal.p, "eye", eye);
                vec(ctx, metal.p, "sun", sun);
            }
            let setup = |travel, turn, inside: bool| {
                if !shadow {
                    let [l, r] = machine::chain_steps(travel, turn);
                    ctx.uniform_2_i32(ctx.get_uniform_location(metal.p, "steps").as_ref(), l, r);
                    ctx.uniform_1_i32(
                        ctx.get_uniform_location(metal.p, "inside").as_ref(),
                        i32::from(inside),
                    );
                }
            };
            let cab = camera.mode == 3 && g.walker.is_none();
            if near_hoe {
                setup(g.travel, g.turn_distance, cab && !g.dozer_active);
                for (piece, tr) in self
                    .pieces
                    .iter()
                    .zip(&transforms)
                    .take(self.pieces.len() - 1)
                {
                    metal.transform(ctx, g.body * *tr);
                    piece.draw(ctx);
                }
            }
            if near_blade {
                setup(d.travel, d.turn_distance, cab && g.dozer_active);
                for (piece, tr) in self.pieces[..13]
                    .iter()
                    .zip(&tracks)
                    .chain(self.bulldozer.iter().zip(&dozer).take(dozer.len() - 1))
                {
                    metal.transform(ctx, d.body * *tr);
                    piece.draw(ctx);
                }
            }
            ctx.use_program(Some(p));
            pipeline.transform(ctx, Mat4::IDENTITY);
            self.active.draw(ctx);
            self.props.draw(ctx);
            self.terrain.draw(ctx);
            self.outer.draw(ctx);
            self.stones.draw(ctx);
            if self.smooth && !shadow {
                ctx.enable(gl::SAMPLE_ALPHA_TO_COVERAGE);
            }
            // Leaf cards are visible from either side in both passes.
            ctx.disable(gl::CULL_FACE);
            for tile in &self.trees {
                // A crown can reach a full tree length beyond its root tile.
                let reach = if tile.tipped { 28. } else { 0. };
                let diff = tile.center - eye;
                let d = diff.length();
                if shadow {
                    if tile.center.xz().distance(at) > 54. + reach {
                        continue;
                    }
                } else if d > 176. + reach || diff.dot(forward) < 0.77 * d - 29. - reach {
                    continue;
                }
                if d < forest::LOD_DISTANCE && tile.near.count > 0 {
                    tile.near.draw(ctx);
                } else {
                    tile.far.draw(ctx);
                }
            }
            if shadow {
                continue;
            }
            ctx.disable(gl::SAMPLE_ALPHA_TO_COVERAGE);
            ctx.use_program(Some(self.sky));
            mat(ctx, self.sky, "inverseVP", vp.inverse());
            vec(ctx, self.sky, "eye", eye);
            vec(ctx, self.sky, "sun", sun);
            ctx.depth_func(gl::LEQUAL);
            ctx.depth_mask(false);
            ctx.bind_vertex_array(Some(self.empty));
            ctx.draw_arrays(gl::TRIANGLES, 0, 3);
            ctx.enable(gl::BLEND);
            ctx.use_program(Some(metal.p));
            if near_hoe {
                setup(g.travel, g.turn_distance, cab && !g.dozer_active);
                metal.transform(ctx, g.body * *transforms.last().unwrap());
                self.pieces.last().unwrap().draw(ctx);
            }
            if near_blade {
                setup(d.travel, d.turn_distance, cab && g.dozer_active);
                metal.transform(ctx, d.body * *dozer.last().unwrap());
                self.bulldozer.last().unwrap().draw(ctx);
            }
            ctx.use_program(Some(p));
            self.dust.draw(ctx);
            ctx.disable(gl::BLEND);
            ctx.depth_mask(true);
        }
        ctx.disable(gl::DEPTH_TEST);
        if self.smooth {
            ctx.bind_framebuffer(gl::READ_FRAMEBUFFER, Some(self.msaa));
            ctx.bind_framebuffer(gl::DRAW_FRAMEBUFFER, Some(self.frame.fb));
            ctx.blit_framebuffer(
                0,
                0,
                w.width,
                w.height,
                0,
                0,
                w.width,
                w.height,
                gl::COLOR_BUFFER_BIT | gl::DEPTH_BUFFER_BIT,
                gl::NEAREST,
            );
        }
        ctx.bind_framebuffer(gl::FRAMEBUFFER, None);
        bind(ctx, 0, self.frame.color.unwrap());
        bind(ctx, 1, self.frame.depth);
        ctx.use_program(Some(self.post));
        ctx.bind_vertex_array(Some(self.empty));
        ctx.draw_arrays(gl::TRIANGLES, 0, 3);
    }
}
pub unsafe fn capture(w: &Window, path: &str) {
    let mut px = vec![0u8; (w.width * w.height * 4) as usize];
    w.gl.read_pixels(
        0,
        0,
        w.width,
        w.height,
        gl::RGBA,
        gl::UNSIGNED_BYTE,
        gl::PixelPackData::Slice(Some(&mut px)),
    );
    let img = image::RgbaImage::from_raw(w.width as u32, w.height as u32, px).unwrap();
    image::imageops::flip_vertical(&img).save(path).unwrap();
}

#[cfg(test)]
mod camera_tests {
    use super::*;
    #[test]
    fn orbit_clears_a_ridge_between_the_camera_and_cab() {
        let mut game = Game::new();
        let cam = Camera {
            angle: 0.,
            elevation: 0.,
            distance: 14.,
            mode: 0,
        };
        let (before, _, dir, distance) = cam.view(&game, 16. / 9.);
        let target = before + dir * distance;
        let ridge = before.lerp(target, 0.5);
        for (k, _) in game.ground.brush(ridge.xz(), 0.8) {
            game.ground.cells[k][0] = ridge.y + 2.;
        }
        let (eye, _, front, range) = cam.view(&game, 16. / 9.);
        assert!(eye.lerp(target, 0.5).y > ridge.y + 2.4);
        assert!(target.distance(eye + front * range) < 0.001);
        assert_eq!(Camera { mode: 3, ..cam }.view(&game, 16. / 9.).3, 0.);
    }
}
