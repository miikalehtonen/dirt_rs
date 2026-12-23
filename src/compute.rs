//! Small, runtime-loaded OpenCL 1.2 interface. All slices remain alive until the
//! in-order queue finishes. Driver objects are owned by one simulation thread.
use libloading::Library;
use std::{
    ffi::{c_void, CStr},
    mem::size_of,
    ptr::{null, null_mut},
};
type Id = *mut c_void;
type Err = i32;
macro_rules! api {
    ($($name:ident($($arg:ty),*) -> $ret:ty;)*) => {
        #[allow(non_snake_case)]
        struct Cl { $( $name:unsafe extern "system" fn($($arg),*) -> $ret, )* _lib:Library }
        impl Cl{
            unsafe fn open()->Self{
                let lib=Library::from(libloading::os::windows::Library::load_with_flags(
                    "OpenCL.dll",windows_sys::Win32::System::LibraryLoader::LOAD_LIBRARY_SEARCH_SYSTEM32
                ).expect("OpenCL.dll puuttuu"));
                Self{$($name:*lib.get(stringify!($name).as_bytes()).expect(stringify!($name)),)* _lib:lib}
            }
        }
    }
}
api! {
    clGetPlatformIDs(u32,*mut Id,*mut u32)->Err;
    clGetDeviceIDs(Id,u64,u32,*mut Id,*mut u32)->Err;
    clGetDeviceInfo(Id,u32,usize,Id,*mut usize)->Err;
    clCreateContext(*const isize,u32,*const Id,Id,Id,*mut Err)->Id;
    clCreateCommandQueue(Id,Id,u64,*mut Err)->Id;
    clCreateProgramWithSource(Id,u32,*const *const u8,*const usize,*mut Err)->Id;
    clBuildProgram(Id,u32,*const Id,*const u8,Id,Id)->Err;
    clGetProgramBuildInfo(Id,Id,u32,usize,Id,*mut usize)->Err;
    clCreateKernel(Id,*const u8,*mut Err)->Id;
    clCreateBuffer(Id,u64,usize,Id,*mut Err)->Id;
    clSetKernelArg(Id,u32,usize,*const c_void)->Err;
    clEnqueueWriteBuffer(Id,Id,u32,usize,usize,*const c_void,u32,*const Id,*mut Id)->Err;
    clEnqueueReadBuffer(Id,Id,u32,usize,usize,Id,u32,*const Id,*mut Id)->Err;
    clEnqueueNDRangeKernel(Id,Id,u32,*const usize,*const usize,*const usize,u32,*const Id,*mut Id)->Err;
    clReleaseMemObject(Id)->Err;
    clReleaseKernel(Id)->Err;
    clReleaseProgram(Id)->Err;
    clReleaseCommandQueue(Id)->Err;
    clReleaseContext(Id)->Err;
}
#[track_caller]
fn ok(code: Err) {
    assert_eq!(code, 0, "OpenCL error {code}");
}
pub struct Soil {
    cl: Cl,
    ctx: Id,
    queue: Id,
    program: Id,
    kernel: Id,
    buf: [Id; 3],
    n: usize,
    blade: [f32; 8],
    pub device: String,
    pub dispatches: u64,
}
impl Soil {
    pub fn new(n: usize, step: f32) -> Self {
        unsafe {
            let cl = Cl::open();
            let mut platforms = [null_mut(); 16];
            let mut count = 0;
            ok((cl.clGetPlatformIDs)(
                16,
                platforms.as_mut_ptr(),
                &mut count,
            ));
            let mut dev = null_mut();
            let found = platforms
                .iter()
                .take(count as usize)
                .any(|&p| (cl.clGetDeviceIDs)(p, 4, 1, &mut dev, null_mut()) == 0);
            assert!(found, "OpenCL GPU puuttuu. Tarkista näytönohjaimen ajuri.");
            let mut name = [0u8; 256];
            ok((cl.clGetDeviceInfo)(
                dev,
                0x102B,
                name.len(),
                name.as_mut_ptr().cast(),
                null_mut(),
            ));
            let device = CStr::from_bytes_until_nul(&name)
                .unwrap()
                .to_string_lossy()
                .into_owned();
            let mut e = 0;
            let ctx = (cl.clCreateContext)(null(), 1, &dev, null_mut(), null_mut(), &mut e);
            ok(e);
            let queue = (cl.clCreateCommandQueue)(ctx, dev, 0, &mut e);
            ok(e);
            let src = include_bytes!("soil.cl");
            let program = (cl.clCreateProgramWithSource)(ctx, 1, &src.as_ptr(), &src.len(), &mut e);
            ok(e);
            if (cl.clBuildProgram)(program, 1, &dev, null(), null_mut(), null_mut()) != 0 {
                let mut log = [0u8; 8192];
                (cl.clGetProgramBuildInfo)(
                    program,
                    dev,
                    0x1183,
                    log.len(),
                    log.as_mut_ptr().cast(),
                    null_mut(),
                );
                panic!(
                    "OpenCL build: {}",
                    String::from_utf8_lossy(&log).trim_end_matches('\0')
                );
            }
            let kernel = (cl.clCreateKernel)(program, c"settle".as_ptr().cast(), &mut e);
            ok(e);
            let buf = std::array::from_fn(|_| {
                let b = (cl.clCreateBuffer)(ctx, 1, n * n * 8, null_mut(), &mut e);
                ok(e);
                b
            });
            // Relaxation iterations ping-pong only the height and bedrock
            // fields. The third input is constant for one physics update.
            ok((cl.clSetKernelArg)(
                kernel,
                2,
                size_of::<Id>(),
                (&buf[2] as *const Id).cast(),
            ));
            ok((cl.clSetKernelArg)(
                kernel,
                3,
                size_of::<f32>(),
                (&step as *const f32).cast(),
            ));
            Self {
                cl,
                ctx,
                queue,
                program,
                kernel,
                buf,
                n,
                blade: [0.; 8],
                device,
                dispatches: 0,
            }
        }
    }
    // Two packed float4s are passed by value. Moving a resting barrier
    // releases its supported bank even if no new cutting took place.
    pub fn set_blade(&mut self, blade: [f32; 8]) -> bool {
        let changed = self
            .blade
            .iter()
            .zip(blade)
            .any(|(&a, b)| (a - b).abs() > 0.0005);
        let release = self.blade[7] > 0. && changed;
        if changed {
            self.blade = blade;
        }
        release
    }
    pub fn relax(&mut self, data: &mut [[f32; 2]], ground: &[[f32; 2]], iterations: usize) {
        unsafe {
            assert_eq!(data.len(), self.n * self.n);
            assert_eq!(ground.len(), data.len());
            let c = &self.cl;
            ok((c.clSetKernelArg)(
                self.kernel,
                4,
                size_of::<[f32; 8]>(),
                self.blade.as_ptr().cast(),
            ));
            let bytes = std::mem::size_of_val(data);
            for (dest, ptr) in [(self.buf[0], data.as_ptr()), (self.buf[2], ground.as_ptr())] {
                ok((c.clEnqueueWriteBuffer)(
                    self.queue,
                    dest,
                    1,
                    0,
                    bytes,
                    ptr.cast(),
                    0,
                    null(),
                    null_mut(),
                ));
            }
            for i in 0..iterations {
                for j in 0..2 {
                    ok((c.clSetKernelArg)(
                        self.kernel,
                        j as u32,
                        size_of::<Id>(),
                        (&self.buf[(i + j) & 1] as *const Id).cast(),
                    ));
                }
                ok((c.clEnqueueNDRangeKernel)(
                    self.queue,
                    self.kernel,
                    2,
                    null(),
                    [self.n, self.n].as_ptr(),
                    null(),
                    0,
                    null(),
                    null_mut(),
                ));
            }
            ok((c.clEnqueueReadBuffer)(
                self.queue,
                self.buf[iterations & 1],
                1,
                0,
                bytes,
                data.as_mut_ptr().cast(),
                0,
                null(),
                null_mut(),
            ));
            self.dispatches += iterations as u64;
        }
    }
}
impl Drop for Soil {
    fn drop(&mut self) {
        unsafe {
            for b in self.buf {
                (self.cl.clReleaseMemObject)(b);
            }
            (self.cl.clReleaseKernel)(self.kernel);
            (self.cl.clReleaseProgram)(self.program);
            (self.cl.clReleaseCommandQueue)(self.queue);
            (self.cl.clReleaseContext)(self.ctx);
        }
    }
}
