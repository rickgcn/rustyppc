//! Windows 11 Fluent theme detection, system accent reading, and DWM/UxTheme dark-mode hooks.

use std::ffi::c_void;

use rustyppc_ui::core::store::ThemeMode;
use windows::Win32::Foundation::{COLORREF, HWND};
use windows::Win32::Graphics::Direct2D::Common::D2D1_COLOR_F;
use windows::Win32::Graphics::Dwm::{DWMWA_USE_IMMERSIVE_DARK_MODE, DwmSetWindowAttribute};
use windows::Win32::System::LibraryLoader::{GetProcAddress, LoadLibraryW};
use windows::Win32::System::Registry::{HKEY_CURRENT_USER, RRF_RT_REG_DWORD, RegGetValueW};
use windows::core::{PCSTR, w};

/// RGB color helper convertible to both Direct2D `D2D1_COLOR_F` and Win32 GDI `COLORREF`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rgb {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Rgb {
    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }

    pub fn d2d(self) -> D2D1_COLOR_F {
        self.d2d_alpha(1.0)
    }

    pub fn d2d_alpha(self, a: f32) -> D2D1_COLOR_F {
        D2D1_COLOR_F {
            r: f32::from(self.r) / 255.0,
            g: f32::from(self.g) / 255.0,
            b: f32::from(self.b) / 255.0,
            a,
        }
    }

    pub const fn colorref(self) -> COLORREF {
        COLORREF((self.r as u32) | ((self.g as u32) << 8) | ((self.b as u32) << 16))
    }

    /// Blends `self` toward `other` by `t` (`0.0..=1.0`).
    pub fn lerp(self, other: Self, t: f32) -> Self {
        let t = t.clamp(0.0, 1.0);
        let mix = |a: u8, b: u8| -> u8 {
            (f32::from(a) + (f32::from(b) - f32::from(a)) * t)
                .round()
                .clamp(0.0, 255.0) as u8
        };
        Self::new(
            mix(self.r, other.r),
            mix(self.g, other.g),
            mix(self.b, other.b),
        )
    }

    /// Relative luminance (`0.0..=1.0`) for picking dark vs white text on an accent button.
    pub fn luminance(self) -> f32 {
        (0.2126 * f32::from(self.r) + 0.7152 * f32::from(self.g) + 0.0722 * f32::from(self.b))
            / 255.0
    }
}

/// Complete Windows 11 Fluent color palette resolved for Dark or Light appearance.
#[derive(Debug, Clone, Copy)]
pub struct WinPalette {
    pub is_dark: bool,
    pub bg_sidebar: Rgb,
    pub bg_canvas: Rgb,
    pub bg_card: Rgb,
    pub bg_control: Rgb,
    pub bg_hover: Rgb,
    pub bg_pressed: Rgb,
    pub bg_selected: Rgb,
    pub bg_menubar: Rgb,
    pub bg_input: Rgb,
    pub border: Rgb,
    pub border_strong: Rgb,
    pub text_primary: Rgb,
    pub text_secondary: Rgb,
    pub text_muted: Rgb,
    pub accent: Rgb,
    pub accent_hover: Rgb,
    pub accent_pressed: Rgb,
    pub accent_text: Rgb,
    pub running: Rgb,
    pub paused: Rgb,
    pub stopped: Rgb,
    pub faulted: Rgb,
    pub danger_border: Rgb,
}

impl WinPalette {
    pub fn resolve(mode: ThemeMode) -> Self {
        let is_dark = match mode {
            ThemeMode::System => system_prefers_dark(),
            ThemeMode::Light => false,
            ThemeMode::Dark => true,
        };
        let raw_accent = read_windows_accent().unwrap_or(if is_dark {
            Rgb::new(96, 205, 255)
        } else {
            Rgb::new(0, 103, 192)
        });

        if is_dark {
            // Ensure the dark-mode accent has comfortable luminance on dark surfaces.
            let accent = if raw_accent.luminance() < 0.35 {
                raw_accent.lerp(Rgb::new(255, 255, 255), 0.35)
            } else {
                raw_accent
            };
            let accent_text = if accent.luminance() > 0.52 {
                Rgb::new(16, 18, 22)
            } else {
                Rgb::new(255, 255, 255)
            };
            Self {
                is_dark: true,
                bg_sidebar: Rgb::new(28, 28, 28),
                bg_canvas: Rgb::new(32, 32, 32),
                bg_card: Rgb::new(40, 40, 40),
                bg_control: Rgb::new(47, 47, 47),
                bg_hover: Rgb::new(56, 56, 56),
                bg_pressed: Rgb::new(38, 38, 38),
                bg_selected: Rgb::new(48, 48, 48),
                bg_menubar: Rgb::new(28, 28, 28),
                bg_input: Rgb::new(36, 36, 36),
                border: Rgb::new(54, 54, 54),
                border_strong: Rgb::new(72, 72, 72),
                text_primary: Rgb::new(243, 243, 243),
                text_secondary: Rgb::new(186, 186, 186),
                text_muted: Rgb::new(134, 134, 134),
                accent,
                accent_hover: accent.lerp(Rgb::new(255, 255, 255), 0.12),
                accent_pressed: accent.lerp(Rgb::new(0, 0, 0), 0.14),
                accent_text,
                running: Rgb::new(60, 203, 90),
                paused: Rgb::new(245, 176, 42),
                stopped: Rgb::new(138, 138, 138),
                faulted: Rgb::new(255, 107, 107),
                danger_border: Rgb::new(220, 76, 76),
            }
        } else {
            let accent = if raw_accent.luminance() > 0.65 {
                raw_accent.lerp(Rgb::new(0, 0, 0), 0.30)
            } else {
                raw_accent
            };
            let accent_text = if accent.luminance() > 0.55 {
                Rgb::new(20, 20, 20)
            } else {
                Rgb::new(255, 255, 255)
            };
            Self {
                is_dark: false,
                bg_sidebar: Rgb::new(243, 243, 243),
                bg_canvas: Rgb::new(249, 249, 249),
                bg_card: Rgb::new(255, 255, 255),
                bg_control: Rgb::new(246, 246, 246),
                bg_hover: Rgb::new(235, 235, 235),
                bg_pressed: Rgb::new(224, 224, 224),
                bg_selected: Rgb::new(232, 232, 232),
                bg_menubar: Rgb::new(243, 243, 243),
                bg_input: Rgb::new(255, 255, 255),
                border: Rgb::new(226, 226, 226),
                border_strong: Rgb::new(198, 198, 198),
                text_primary: Rgb::new(26, 26, 26),
                text_secondary: Rgb::new(92, 92, 92),
                text_muted: Rgb::new(136, 136, 136),
                accent,
                accent_hover: accent.lerp(Rgb::new(0, 0, 0), 0.08),
                accent_pressed: accent.lerp(Rgb::new(0, 0, 0), 0.18),
                accent_text,
                running: Rgb::new(22, 152, 62),
                paused: Rgb::new(196, 122, 12),
                stopped: Rgb::new(130, 130, 130),
                faulted: Rgb::new(209, 52, 56),
                danger_border: Rgb::new(209, 52, 56),
            }
        }
    }
}

/// Reads Windows 10/11 `AppsUseLightTheme` registry key (`0` = dark mode, `1` = light mode).
pub fn system_prefers_dark() -> bool {
    read_hkcu_dword(
        w!("Software\\Microsoft\\Windows\\CurrentVersion\\Themes\\Personalize"),
        w!("AppsUseLightTheme"),
    )
    .is_some_and(|v| v == 0)
}

/// Reads Windows DWM `AccentColor` (`AABBGGRR` DWORD).
fn read_windows_accent() -> Option<Rgb> {
    let abgr = read_hkcu_dword(w!("Software\\Microsoft\\Windows\\DWM"), w!("AccentColor"))?;
    let r = (abgr & 0xFF) as u8;
    let g = ((abgr >> 8) & 0xFF) as u8;
    let b = ((abgr >> 16) & 0xFF) as u8;
    Some(Rgb::new(r, g, b))
}

fn read_hkcu_dword(subkey: windows::core::PCWSTR, value: windows::core::PCWSTR) -> Option<u32> {
    let mut data = 0u32;
    let mut size = std::mem::size_of::<u32>() as u32;
    // SAFETY: `data` is a valid stack `u32` and `size` matches its exact byte size.
    let status = unsafe {
        RegGetValueW(
            HKEY_CURRENT_USER,
            subkey,
            value,
            RRF_RT_REG_DWORD,
            None,
            Some((&raw mut data).cast::<c_void>()),
            Some(&raw mut size),
        )
    };
    status.is_ok().then_some(data)
}

/// Applies the Windows 10/11 immersive dark-mode attribute to a window's native title bar.
pub fn apply_titlebar_dark_mode(hwnd: HWND, dark: bool) {
    let val: i32 = i32::from(dark);
    // SAFETY: `DWMWA_USE_IMMERSIVE_DARK_MODE` takes a `BOOL` (`i32`) of size 4 bytes.
    let _ = unsafe {
        DwmSetWindowAttribute(
            hwnd,
            DWMWA_USE_IMMERSIVE_DARK_MODE,
            (&raw const val).cast::<c_void>(),
            std::mem::size_of::<i32>() as u32,
        )
    };
}

/// Enables dark Win32 popup menus for the process when `dark` is `true` (Windows 10 1903+ `uxtheme`).
pub fn set_process_dark_menus(dark: bool) {
    // SAFETY: `uxtheme.dll` ordinals 135 (`SetPreferredAppMode`) and 136 (`FlushMenuThemes`) are
    // queried dynamically and invoked only when present.
    unsafe {
        let Ok(hmod) = LoadLibraryW(w!("uxtheme.dll")) else {
            return;
        };
        if let Some(proc) = GetProcAddress(hmod, PCSTR(135usize as *const u8)) {
            let set_mode: extern "system" fn(i32) -> i32 = std::mem::transmute(proc);
            // 2 = ForceDark, 3 = ForceLight
            let _ = set_mode(if dark { 2 } else { 3 });
        }
        if let Some(proc) = GetProcAddress(hmod, PCSTR(136usize as *const u8)) {
            let flush: extern "system" fn() = std::mem::transmute(proc);
            flush();
        }
    }
}

/// Applies the Windows 10/11 dark or light Explorer scrollbar theme to a child control (e.g. `EDIT`).
pub fn apply_control_dark_scrollbar(hwnd: HWND, dark: bool) {
    // SAFETY: Dynamically resolves `SetWindowTheme` from `uxtheme.dll` and passes static UTF-16 names.
    unsafe {
        let Ok(hmod) = LoadLibraryW(w!("uxtheme.dll")) else {
            return;
        };
        if let Some(proc) = GetProcAddress(hmod, windows::core::s!("SetWindowTheme")) {
            let set_theme: unsafe extern "system" fn(
                HWND,
                windows::core::PCWSTR,
                windows::core::PCWSTR,
            ) -> windows::core::HRESULT = std::mem::transmute(proc);
            let theme = if dark {
                w!("DarkMode_Explorer")
            } else {
                w!("Explorer")
            };
            let _ = set_theme(hwnd, theme, windows::core::PCWSTR::null());
        }
    }
}
