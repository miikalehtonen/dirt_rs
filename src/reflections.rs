//! Low-resolution radiance from the actual work site. Only the landscape,
//! trees, fixed structures and sky go in this map. The machine is excluded.
use super::*;

const SIZE: i32 = 256;
const VIEWS: [(Vec3, Vec3); 6] = [
    (Vec3::X, Vec3::NEG_Y),
    (Vec3::NEG_X, Vec3::NEG_Y),
    (Vec3::Y, Vec3::Z),
    (Vec3::NEG_Y, Vec3::NEG_Z),
    (Vec3::Z, Vec3::NEG_Y),
    (Vec3::NEG_Z, Vec3::NEG_Y),
];

pub(super) struct Probe {
    fb: NativeFramebuffer,
    map: NativeTexture,
    eye: Vec3,
    next: usize,
    ready: bool,
}
impl Probe {
    pub(super) unsafe fn new(ctx: &Context) -> Self {
        let map = ctx.create_texture().unwrap();
        let fb = ctx.create_framebuffer().unwrap();
        ctx.active_texture(gl::TEXTURE0 + 18);
        ctx.bind_texture(gl::TEXTURE_CUBE_MAP, Some(map));
        ctx.tex_storage_2d(gl::TEXTURE_CUBE_MAP, 9, gl::RGBA16F, SIZE, SIZE);
        for (key, value) in [
            (gl::TEXTURE_WRAP_S, gl::CLAMP_TO_EDGE),
            (gl::TEXTURE_WRAP_T, gl::CLAMP_TO_EDGE),
            (gl::TEXTURE_WRAP_R, gl::CLAMP_TO_EDGE),
            (gl::TEXTURE_MIN_FILTER, gl::LINEAR_MIPMAP_LINEAR),
            (gl::TEXTURE_MAG_FILTER, gl::LINEAR),
        ] {
            ctx.tex_parameter_i32(gl::TEXTURE_CUBE_MAP, key, value as i32);
        }
        ctx.enable(gl::TEXTURE_CUBE_MAP_SEAMLESS);
        let z = ctx.create_renderbuffer().unwrap();
        ctx.bind_framebuffer(gl::FRAMEBUFFER, Some(fb));
        ctx.bind_renderbuffer(gl::RENDERBUFFER, Some(z));
        ctx.renderbuffer_storage(gl::RENDERBUFFER, gl::DEPTH_COMPONENT24, SIZE, SIZE);
        ctx.framebuffer_renderbuffer(
            gl::FRAMEBUFFER,
            gl::DEPTH_ATTACHMENT,
            gl::RENDERBUFFER,
            Some(z),
        );
        ctx.bind_framebuffer(gl::FRAMEBUFFER, None);
        Self {
            fb,
            map,
            eye: Vec3::ZERO,
            next: 0,
            ready: false,
        }
    }
}
impl Renderer {
    pub(super) unsafe fn update_reflections(
        &mut self,
        ctx: &Context,
        g: &Game,
        sun: Vec3,
        light: Mat4,
    ) {
        let probe = &mut self.probe;
        // First frame builds the whole probe. Travel refreshes just one face per
        // frame for six frames every eight metres. Slewing costs no extra draws.
        if probe.next == 0 {
            let pos = g.focus();
            let at = Vec3::new(pos.x, g.ground.height(pos) + 2.35, pos.y);
            if probe.ready && at.distance_squared(probe.eye) < 64. {
                return;
            }
            probe.eye = at;
        }
        let eye = probe.eye;
        bind(ctx, 0, self.map.depth);
        bind(ctx, 1, self.panorama);
        ctx.bind_framebuffer(gl::FRAMEBUFFER, Some(probe.fb));
        ctx.viewport(0, 0, SIZE, SIZE);
        for p in [self.world.p, self.sky] {
            ctx.use_program(Some(p));
            vec(ctx, p, "sun", sun);
            vec(ctx, p, "eye", eye);
            ctx.uniform_1_i32(ctx.get_uniform_location(p, "probe").as_ref(), 1);
        }
        let p = self.world.p;
        ctx.use_program(Some(p));
        mat(ctx, p, "lightVP", light);
        ctx.uniform_1_f32(
            ctx.get_uniform_location(p, "stepSize").as_ref(),
            crate::terrain::STEP,
        );
        ctx.uniform_1_f32(ctx.get_uniform_location(p, "time").as_ref(), g.elapsed);
        self.world.transform(ctx, Mat4::IDENTITY);
        let projection = Mat4::perspective_rh_gl(std::f32::consts::FRAC_PI_2, 1., 0.12, 285.);
        let end = if probe.ready {
            probe.next + 1
        } else {
            VIEWS.len()
        };
        for (i, &(forward, up)) in VIEWS.iter().enumerate().take(end).skip(probe.next) {
            ctx.framebuffer_texture_2d(
                gl::FRAMEBUFFER,
                gl::COLOR_ATTACHMENT0,
                gl::TEXTURE_CUBE_MAP_POSITIVE_X + i as u32,
                Some(probe.map),
                0,
            );
            if !probe.ready {
                assert_eq!(
                    ctx.check_framebuffer_status(gl::FRAMEBUFFER),
                    gl::FRAMEBUFFER_COMPLETE
                );
            }
            ctx.clear(gl::DEPTH_BUFFER_BIT);
            let vp = projection * Mat4::look_at_rh(eye, eye + forward, up);
            ctx.use_program(Some(p));
            mat(ctx, p, "vp", vp);
            self.props.draw(ctx);
            self.terrain.draw(ctx);
            self.outer.draw(ctx);
            for t in &self.trees {
                let d = t.center - eye;
                let reach = if t.tipped { 57. } else { 29. };
                if d.dot(forward) > 0.54 * d.length() - reach {
                    t.far.draw(ctx);
                }
            }
            ctx.use_program(Some(self.sky));
            mat(ctx, self.sky, "inverseVP", vp.inverse());
            ctx.depth_func(gl::LEQUAL);
            ctx.bind_vertex_array(Some(self.empty));
            ctx.draw_arrays(gl::TRIANGLES, 0, 3);
            ctx.depth_func(gl::LESS);
        }
        ctx.bind_framebuffer(gl::FRAMEBUFFER, None);
        probe.next = end % 6;
        if probe.next == 0 {
            ctx.active_texture(gl::TEXTURE0 + 18);
            ctx.generate_mipmap(gl::TEXTURE_CUBE_MAP);
            probe.ready = true;
        }
        for prog in [self.sky, p] {
            ctx.use_program(Some(prog));
            ctx.uniform_1_i32(ctx.get_uniform_location(prog, "probe").as_ref(), 0);
        }
    }
}
