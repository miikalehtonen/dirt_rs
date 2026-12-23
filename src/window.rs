use std::{
    ffi::CString,
    ptr::{null, null_mut},
};
use windows_sys::{
    core::w,
    Win32::{
        Foundation::*,
        Graphics::{Gdi::*, OpenGL::*},
        System::LibraryLoader::*,
        UI::{Accessibility::NotifyWinEvent, HiDpi::*, WindowsAndMessaging::*},
    },
};

pub fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain([0]).collect()
}
pub fn error(s: &str) {
    unsafe {
        MessageBoxW(null_mut(), wide(s).as_ptr(), w!("Dirt RS"), MB_ICONERROR);
    }
}
unsafe extern "system" fn proc(hwnd: HWND, msg: u32, w: WPARAM, l: LPARAM) -> LRESULT {
    match msg {
        WM_CLOSE => {
            PostQuitMessage(0);
            0
        }
        WM_ERASEBKGND => 1,
        _ => DefWindowProcW(hwnd, msg, w, l),
    }
}
pub struct Window {
    hwnd: HWND,
    hidden: bool,
    dc: HDC,
    rc: HGLRC,
    pub gl: glow::Context,
    pub width: i32,
    pub height: i32,
    pub down: [bool; 256],
    pub hit: [bool; 256],
    return_cursor: Option<POINT>,
    pub wheel: f32,
    pub focus: bool,
}
impl Window {
    pub fn new(hidden: bool) -> Self {
        unsafe {
            SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
            let instance = GetModuleHandleW(null());
            let class = WNDCLASSW {
                style: CS_OWNDC,
                lpfnWndProc: Some(proc),
                hInstance: instance,
                lpszClassName: w!("DirtRsWindow"),
                hCursor: LoadCursorW(null_mut(), IDC_ARROW),
                ..Default::default()
            };
            assert_ne!(RegisterClassW(&class), 0);
            let (width, height) = if hidden {
                (1920, 1080)
            } else {
                (GetSystemMetrics(SM_CXSCREEN), GetSystemMetrics(SM_CYSCREEN))
            };
            let hwnd = CreateWindowExW(
                0,
                class.lpszClassName,
                w!("Dirt RS"),
                WS_POPUP,
                0,
                0,
                width,
                height,
                null_mut(),
                null_mut(),
                instance,
                null(),
            );
            assert!(!hwnd.is_null());
            let dc = GetDC(hwnd);
            let fmt = PIXELFORMATDESCRIPTOR {
                nSize: std::mem::size_of::<PIXELFORMATDESCRIPTOR>() as u16,
                nVersion: 1,
                dwFlags: PFD_DRAW_TO_WINDOW | PFD_DOUBLEBUFFER | PFD_SUPPORT_OPENGL,
                iPixelType: PFD_TYPE_RGBA,
                cColorBits: 32,
                cDepthBits: 24,
                ..Default::default()
            };
            let index = ChoosePixelFormat(dc, &fmt);
            assert!(
                index != 0 && SetPixelFormat(dc, index, &fmt) != 0,
                "OpenGL pixel format"
            );
            let rc = wglCreateContext(dc);
            assert!(
                !rc.is_null() && wglMakeCurrent(dc, rc) != 0,
                "OpenGL context"
            );
            let dll = GetModuleHandleW(w!("opengl32.dll"));
            let gl = glow::Context::from_loader_function(|name| {
                let s = CString::new(name).unwrap();
                wglGetProcAddress(s.as_ptr().cast())
                    .or_else(|| GetProcAddress(dll, s.as_ptr().cast()))
                    .map_or(null(), |f| f as *const _)
            });
            if let Some(ext) = wglGetProcAddress(c"wglSwapIntervalEXT".as_ptr().cast()) {
                let interval: unsafe extern "system" fn(i32) -> i32 = std::mem::transmute(ext);
                interval(i32::from(!hidden));
            }
            Self {
                hwnd,
                hidden,
                dc,
                rc,
                gl,
                width,
                height,
                down: [false; 256],
                hit: [false; 256],
                focus: false,
                return_cursor: None,
                wheel: 0.,
            }
        }
    }
    pub fn show(&self) {
        unsafe {
            ShowWindow(self.hwnd, SW_SHOW);
            SetForegroundWindow(self.hwnd);
        }
    }
    pub fn announce(&self, s: &str) {
        unsafe {
            SetWindowTextW(self.hwnd, wide(&format!("Dirt RS  ·  {s}")).as_ptr());
            NotifyWinEvent(EVENT_OBJECT_NAMECHANGE, self.hwnd, OBJID_WINDOW, 0);
        }
    }
    pub fn poll(&mut self) -> bool {
        unsafe {
            let mut msg = MSG::default();
            self.hit.fill(false);
            self.wheel = 0.;
            while PeekMessageW(&mut msg, null_mut(), 0, 0, PM_REMOVE) != 0 {
                let k = msg.wParam & 255;
                match msg.message {
                    WM_QUIT => {
                        self.release_look();
                        return false;
                    }
                    WM_KEYDOWN => {
                        if !self.down[k] {
                            self.hit[k] = true;
                        }
                        self.down[k] = true;
                    }
                    WM_KEYUP | WM_SYSKEYUP => self.down[k] = false,
                    WM_MOUSEWHEEL => self.wheel += (msg.wParam >> 16) as i16 as f32 / 120.,
                    _ => (),
                }
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }
            self.focus =
                self.hidden || (GetForegroundWindow() == self.hwnd && IsIconic(self.hwnd) == 0);
            if !self.focus {
                self.release_look();
                self.down.fill(false);
                self.hit.fill(false);
            }
            true
        }
    }

    pub fn release_look(&mut self) {
        if let Some(p) = self.return_cursor.take() {
            unsafe {
                if GetForegroundWindow() == self.hwnd {
                    SetCursorPos(p.x, p.y);
                }
                ShowCursor(1);
            }
        }
    }

    // One capture spans walking, boarding and all vehicle cameras. Only
    // transitions into/out of play may change the Windows cursor counter.
    pub fn camera_motion(&mut self, playing: bool) -> (f32, f32) {
        unsafe {
            if self.hidden || !playing || !self.focus || GetForegroundWindow() != self.hwnd {
                self.release_look();
                return (0., 0.);
            }
            let mut p = POINT::default();
            let mut center = POINT {
                x: self.width / 2,
                y: self.height / 2,
            };
            if GetCursorPos(&mut p) == 0 || ClientToScreen(self.hwnd, &mut center) == 0 {
                self.release_look();
                return (0., 0.);
            }
            let entering = self.return_cursor.is_none();
            if entering {
                self.return_cursor = Some(p);
                ShowCursor(0);
            }
            if p.x == center.x && p.y == center.y {
                return (0., 0.);
            }
            if SetCursorPos(center.x, center.y) == 0 {
                self.release_look();
                return (0., 0.);
            }
            // Ignore the desktop pointer's offset on entry or resume.
            if entering {
                (0., 0.)
            } else {
                ((p.x - center.x) as f32, (p.y - center.y) as f32)
            }
        }
    }
    pub fn swap(&self) {
        unsafe {
            assert_ne!(SwapBuffers(self.dc), 0);
        }
    }
    // Exercise our own hidden HWND without moving the cursor or injecting system input.
    pub fn check_input(&mut self) {
        assert!(self.hidden);
        for playing in [true, true, false, true] {
            assert_eq!(self.camera_motion(playing), (0., 0.));
            assert!(self.return_cursor.is_none());
        }
        unsafe {
            for msg in [WM_KEYDOWN, WM_KEYDOWN] {
                assert_ne!(PostMessageW(self.hwnd, msg, 32, 0), 0);
            }
            assert!(self.poll() && self.hit[32] && self.down[32]);
            assert_ne!(PostMessageW(self.hwnd, WM_KEYDOWN, 32, 0), 0);
            assert!(self.poll() && !self.hit[32] && self.down[32]);
            assert_ne!(PostMessageW(self.hwnd, WM_KEYUP, 32, 0), 0);
            assert!(self.poll() && !self.hit[32] && !self.down[32]);
        }
    }
}
impl Drop for Window {
    fn drop(&mut self) {
        self.release_look();
        unsafe {
            wglMakeCurrent(null_mut(), null_mut());
            wglDeleteContext(self.rc);
            ReleaseDC(self.hwnd, self.dc);
            DestroyWindow(self.hwnd);
        }
    }
}

pub struct Font {
    pub bitmap: Vec<u8>,
    pub advance: [f32; 256],
}
impl Font {
    pub fn load() -> Self {
        unsafe {
            let dc = CreateCompatibleDC(null_mut());
            let info = BITMAPINFO {
                bmiHeader: BITMAPINFOHEADER {
                    biSize: std::mem::size_of::<BITMAPINFOHEADER>() as u32,
                    biWidth: 1024,
                    biHeight: -1024,
                    biPlanes: 1,
                    biBitCount: 32,
                    ..Default::default()
                },
                ..Default::default()
            };
            let mut ptr = null_mut();
            let dib = CreateDIBSection(dc, &info, DIB_RGB_COLORS, &mut ptr, null_mut(), 0);
            assert!(!ptr.is_null());
            let saved = SelectObject(dc, dib);
            let font = CreateFontW(
                -43,
                0,
                0,
                0,
                600,
                0,
                0,
                0,
                1,
                0,
                0,
                ANTIALIASED_QUALITY as u32,
                0,
                w!("Segoe UI"),
            );
            let old_font = SelectObject(dc, font);
            SetTextColor(dc, 0xffffff);
            SetBkColor(dc, 0);
            let mut advance = [0.; 256];
            for i in 32u16..=255 {
                let ch = if i == 128 { 0x20acu16 } else { i };
                let mut s = SIZE::default();
                GetTextExtentPoint32W(dc, &ch, 1, &mut s);
                advance[i as usize] = s.cx as f32;
                TextOutW(
                    dc,
                    (i % 16) as i32 * 64 + 4,
                    (i / 16) as i32 * 64 + 4,
                    &ch,
                    1,
                );
            }
            GdiFlush();
            let bitmap = std::slice::from_raw_parts(ptr as *const u8, 4 * 1024 * 1024)
                .as_chunks::<4>()
                .0
                .iter()
                .map(|p| p[0])
                .collect();
            SelectObject(dc, old_font);
            SelectObject(dc, saved);
            DeleteObject(font);
            DeleteObject(dib);
            DeleteDC(dc);
            Self { bitmap, advance }
        }
    }
}
