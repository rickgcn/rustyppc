//! Direct2D + DirectWrite hardware-accelerated canvas and typography wrapper.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use rustyppc_ui::core::display::{compute_picture_rect, should_use_nearest};
use rustyppc_ui::core::store::{FilterMode, ScaleMode, decode_rgba_png};
use rustyppc_vmm::display::DisplayViewport;
use windows::Win32::Foundation::{HWND, RECT};
use windows::Win32::Graphics::Direct2D::Common::{
    D2D_RECT_F, D2D_SIZE_U, D2D1_ALPHA_MODE_IGNORE, D2D1_ALPHA_MODE_PREMULTIPLIED, D2D1_COLOR_F,
    D2D1_PIXEL_FORMAT,
};
use windows::Win32::Graphics::Direct2D::{
    D2D1_ANTIALIAS_MODE_PER_PRIMITIVE, D2D1_BITMAP_INTERPOLATION_MODE_LINEAR,
    D2D1_BITMAP_INTERPOLATION_MODE_NEAREST_NEIGHBOR, D2D1_BITMAP_PROPERTIES,
    D2D1_DRAW_TEXT_OPTIONS_CLIP, D2D1_ELLIPSE, D2D1_FACTORY_TYPE_SINGLE_THREADED,
    D2D1_RENDER_TARGET_PROPERTIES, D2D1_RENDER_TARGET_USAGE_NONE, D2D1_ROUNDED_RECT,
    D2D1_TEXT_ANTIALIAS_MODE_CLEARTYPE, D2D1CreateFactory, ID2D1Bitmap, ID2D1DCRenderTarget,
    ID2D1Factory, ID2D1SolidColorBrush,
};
use windows::Win32::Graphics::DirectWrite::{
    DWRITE_FACTORY_TYPE_SHARED, DWRITE_FONT_STRETCH_NORMAL, DWRITE_FONT_STYLE,
    DWRITE_FONT_STYLE_ITALIC, DWRITE_FONT_STYLE_NORMAL, DWRITE_FONT_WEIGHT,
    DWRITE_FONT_WEIGHT_BOLD, DWRITE_FONT_WEIGHT_MEDIUM, DWRITE_FONT_WEIGHT_NORMAL,
    DWRITE_FONT_WEIGHT_SEMI_BOLD, DWRITE_PARAGRAPH_ALIGNMENT, DWRITE_PARAGRAPH_ALIGNMENT_CENTER,
    DWRITE_PARAGRAPH_ALIGNMENT_NEAR, DWRITE_TEXT_ALIGNMENT, DWRITE_TEXT_ALIGNMENT_CENTER,
    DWRITE_TEXT_ALIGNMENT_LEADING, DWRITE_TEXT_ALIGNMENT_TRAILING, DWRITE_TRIMMING,
    DWRITE_TRIMMING_GRANULARITY_CHARACTER, DWRITE_WORD_WRAPPING_NO_WRAP, DWRITE_WORD_WRAPPING_WRAP,
    DWriteCreateFactory, IDWriteFactory, IDWriteTextFormat,
};
use windows::Win32::Graphics::Dxgi::Common::DXGI_FORMAT_B8G8R8A8_UNORM;
use windows::Win32::Graphics::Gdi::HDC;
use windows::core::w;
use windows_numerics::Vector2;

use crate::shell::win32::theme::Rgb;

/// Logical DIP rectangle.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct RectF {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl RectF {
    pub const fn new(x: f32, y: f32, w: f32, h: f32) -> Self {
        Self { x, y, w, h }
    }

    pub fn right(self) -> f32 {
        self.x + self.w
    }

    pub fn bottom(self) -> f32 {
        self.y + self.h
    }

    pub fn contains(self, px: f32, py: f32) -> bool {
        px >= self.x && px < self.right() && py >= self.y && py < self.bottom()
    }

    pub fn inset(self, dx: f32, dy: f32) -> Self {
        Self::new(
            self.x + dx,
            self.y + dy,
            (self.w - 2.0 * dx).max(0.0),
            (self.h - 2.0 * dy).max(0.0),
        )
    }

    fn d2d(self) -> D2D_RECT_F {
        D2D_RECT_F {
            left: self.x,
            top: self.y,
            right: self.right(),
            bottom: self.bottom(),
        }
    }
}

/// Standardized Fluent typography slots.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextStyle {
    PageTitle,
    SectionTitle,
    Body,
    BodyWrap,
    BodyMedium,
    Caption,
    MonoSmall,
    Icon,
    IconSmall,
}

/// Horizontal text alignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextAlign {
    Left,
    Center,
    Right,
}

struct FontBank {
    page_title: IDWriteTextFormat,
    section_title: IDWriteTextFormat,
    body: IDWriteTextFormat,
    body_wrap: IDWriteTextFormat,
    body_medium: IDWriteTextFormat,
    caption: IDWriteTextFormat,
    mono_small: IDWriteTextFormat,
    term_regular: IDWriteTextFormat,
    term_bold: IDWriteTextFormat,
    term_italic: IDWriteTextFormat,
    term_bold_italic: IDWriteTextFormat,
    icon: IDWriteTextFormat,
    icon_small: IDWriteTextFormat,
}

impl FontBank {
    fn new(dwrite: &IDWriteFactory) -> windows::core::Result<Self> {
        let ui_family = pick_font_family(dwrite, w!("Segoe UI Variable Text"), w!("Segoe UI"));
        let mono_family = pick_font_family(dwrite, w!("Cascadia Mono"), w!("Consolas"));
        let icon_family =
            pick_font_family(dwrite, w!("Segoe Fluent Icons"), w!("Segoe MDL2 Assets"));

        Ok(Self {
            page_title: make_format(dwrite, ui_family, DWRITE_FONT_WEIGHT_SEMI_BOLD, 21.0, false)?,
            section_title: make_format(
                dwrite,
                ui_family,
                DWRITE_FONT_WEIGHT_SEMI_BOLD,
                14.0,
                false,
            )?,
            body: make_format(dwrite, ui_family, DWRITE_FONT_WEIGHT_NORMAL, 13.0, false)?,
            body_wrap: make_format(dwrite, ui_family, DWRITE_FONT_WEIGHT_NORMAL, 13.0, true)?,
            body_medium: make_format(dwrite, ui_family, DWRITE_FONT_WEIGHT_MEDIUM, 13.0, false)?,
            caption: make_format(dwrite, ui_family, DWRITE_FONT_WEIGHT_NORMAL, 11.5, false)?,
            mono_small: make_format(dwrite, mono_family, DWRITE_FONT_WEIGHT_NORMAL, 10.5, false)?,
            term_regular: make_terminal_format(
                dwrite,
                mono_family,
                DWRITE_FONT_WEIGHT_NORMAL,
                DWRITE_FONT_STYLE_NORMAL,
                13.0,
            )?,
            term_bold: make_terminal_format(
                dwrite,
                mono_family,
                DWRITE_FONT_WEIGHT_BOLD,
                DWRITE_FONT_STYLE_NORMAL,
                13.0,
            )?,
            term_italic: make_terminal_format(
                dwrite,
                mono_family,
                DWRITE_FONT_WEIGHT_NORMAL,
                DWRITE_FONT_STYLE_ITALIC,
                13.0,
            )?,
            term_bold_italic: make_terminal_format(
                dwrite,
                mono_family,
                DWRITE_FONT_WEIGHT_BOLD,
                DWRITE_FONT_STYLE_ITALIC,
                13.0,
            )?,
            icon: make_format(dwrite, icon_family, DWRITE_FONT_WEIGHT_NORMAL, 14.5, false)?,
            icon_small: make_format(dwrite, icon_family, DWRITE_FONT_WEIGHT_NORMAL, 9.5, false)?,
        })
    }

    fn terminal_format(&self, bold: bool, italic: bool) -> &IDWriteTextFormat {
        match (bold, italic) {
            (false, false) => &self.term_regular,
            (true, false) => &self.term_bold,
            (false, true) => &self.term_italic,
            (true, true) => &self.term_bold_italic,
        }
    }

    fn format(&self, style: TextStyle) -> &IDWriteTextFormat {
        match style {
            TextStyle::PageTitle => &self.page_title,
            TextStyle::SectionTitle => &self.section_title,
            TextStyle::Body => &self.body,
            TextStyle::BodyWrap => &self.body_wrap,
            TextStyle::BodyMedium => &self.body_medium,
            TextStyle::Caption => &self.caption,
            TextStyle::MonoSmall => &self.mono_small,
            TextStyle::Icon => &self.icon,
            TextStyle::IconSmall => &self.icon_small,
        }
    }
}

fn pick_font_family(
    dwrite: &IDWriteFactory,
    preferred: windows::core::PCWSTR,
    fallback: windows::core::PCWSTR,
) -> windows::core::PCWSTR {
    // SAFETY: DirectWrite system font collection query.
    unsafe {
        let mut collection = None;
        if dwrite
            .GetSystemFontCollection(&raw mut collection, false)
            .is_ok()
            && let Some(coll) = collection
        {
            let mut idx = 0u32;
            let mut exists = windows::core::BOOL(0);
            if coll
                .FindFamilyName(preferred, &raw mut idx, &raw mut exists)
                .is_ok()
                && exists.as_bool()
            {
                return preferred;
            }
        }
    }
    fallback
}

fn make_format(
    dwrite: &IDWriteFactory,
    family: windows::core::PCWSTR,
    weight: DWRITE_FONT_WEIGHT,
    size_dip: f32,
    wrap: bool,
) -> windows::core::Result<IDWriteTextFormat> {
    // SAFETY: Standard DirectWrite text format initialization.
    unsafe {
        let fmt = dwrite.CreateTextFormat(
            family,
            None,
            weight,
            DWRITE_FONT_STYLE_NORMAL,
            DWRITE_FONT_STRETCH_NORMAL,
            size_dip,
            w!("en-US"),
        )?;
        fmt.SetWordWrapping(if wrap {
            DWRITE_WORD_WRAPPING_WRAP
        } else {
            DWRITE_WORD_WRAPPING_NO_WRAP
        })?;
        let trimming = DWRITE_TRIMMING {
            granularity: DWRITE_TRIMMING_GRANULARITY_CHARACTER,
            delimiter: 0,
            delimiterCount: 0,
        };
        let ellipsis = dwrite.CreateEllipsisTrimmingSign(&fmt)?;
        fmt.SetTrimming(&raw const trimming, &ellipsis)?;
        Ok(fmt)
    }
}

fn make_terminal_format(
    dwrite: &IDWriteFactory,
    family: windows::core::PCWSTR,
    weight: DWRITE_FONT_WEIGHT,
    style: DWRITE_FONT_STYLE,
    size_dip: f32,
) -> windows::core::Result<IDWriteTextFormat> {
    // SAFETY: DirectWrite monospace text format with no wrapping or ellipsis trimming for cell grids.
    unsafe {
        let fmt = dwrite.CreateTextFormat(
            family,
            None,
            weight,
            style,
            DWRITE_FONT_STRETCH_NORMAL,
            size_dip,
            w!("en-US"),
        )?;
        fmt.SetWordWrapping(DWRITE_WORD_WRAPPING_NO_WRAP)?;
        fmt.SetTextAlignment(DWRITE_TEXT_ALIGNMENT_LEADING)?;
        fmt.SetParagraphAlignment(DWRITE_PARAGRAPH_ALIGNMENT_CENTER)?;
        Ok(fmt)
    }
}

/// Direct2D/DirectWrite drawing context bound to a Win32 window's paint DC.
pub struct D2dCanvas {
    d2d: ID2D1Factory,
    dwrite: IDWriteFactory,
    fonts: FontBank,
    target: Option<ID2D1DCRenderTarget>,
    brush: Option<ID2D1SolidColorBrush>,
    png_cache: HashMap<PathBuf, Option<(ID2D1Bitmap, u32, u32)>>,
    guest_bitmap: Option<(ID2D1Bitmap, u32, u32)>,
    guest_slug: String,
    guest_seq: u64,
    bgra_scratch: Vec<u8>,
    dpi: f32,
}

impl D2dCanvas {
    pub fn new(_hwnd: HWND, dpi: f32) -> windows::core::Result<Self> {
        // SAFETY: Single-threaded D2D factory and shared DirectWrite factory creation.
        let d2d: ID2D1Factory =
            unsafe { D2D1CreateFactory(D2D1_FACTORY_TYPE_SINGLE_THREADED, None)? };
        let dwrite: IDWriteFactory = unsafe { DWriteCreateFactory(DWRITE_FACTORY_TYPE_SHARED)? };
        let fonts = FontBank::new(&dwrite)?;
        Ok(Self {
            d2d,
            dwrite,
            fonts,
            target: None,
            brush: None,
            png_cache: HashMap::new(),
            guest_bitmap: None,
            guest_slug: String::new(),
            guest_seq: 0,
            bgra_scratch: Vec::new(),
            dpi: dpi.max(96.0),
        })
    }

    pub fn set_dpi(&mut self, dpi: f32) {
        self.dpi = dpi.max(96.0);
        if let Some(ref rt) = self.target {
            // SAFETY: Valid `ID2D1DCRenderTarget`.
            unsafe {
                rt.SetDpi(self.dpi, self.dpi);
            }
        }
    }

    pub fn dpi_scale(&self) -> f32 {
        self.dpi / 96.0
    }

    pub fn invalidate_png_cache(&mut self) {
        self.png_cache.clear();
    }

    pub fn discard_resources(&mut self) {
        self.png_cache.clear();
        self.guest_bitmap = None;
        self.guest_seq = 0;
        self.brush = None;
        self.target = None;
    }

    fn ensure_target(&mut self) -> windows::core::Result<()> {
        if self.target.is_some() {
            return Ok(());
        }
        let props = D2D1_RENDER_TARGET_PROPERTIES {
            pixelFormat: D2D1_PIXEL_FORMAT {
                format: DXGI_FORMAT_B8G8R8A8_UNORM,
                alphaMode: D2D1_ALPHA_MODE_IGNORE,
            },
            dpiX: self.dpi,
            dpiY: self.dpi,
            usage: D2D1_RENDER_TARGET_USAGE_NONE,
            ..Default::default()
        };
        // SAFETY: Creates a Direct2D DC render target paired with a reusable solid brush.
        unsafe {
            let rt = self.d2d.CreateDCRenderTarget(&raw const props)?;
            rt.SetAntialiasMode(D2D1_ANTIALIAS_MODE_PER_PRIMITIVE);
            rt.SetTextAntialiasMode(D2D1_TEXT_ANTIALIAS_MODE_CLEARTYPE);
            let white = D2D1_COLOR_F {
                r: 1.0,
                g: 1.0,
                b: 1.0,
                a: 1.0,
            };
            let brush = rt.CreateSolidColorBrush(&raw const white, None)?;
            self.target = Some(rt);
            self.brush = Some(brush);
        }
        Ok(())
    }

    /// Begins a Direct2D draw batch bound to `hdc` covering `(0, 0)..(width_px, height_px)`.
    pub fn begin_draw(&mut self, hdc: HDC, width_px: u32, height_px: u32, clear: Rgb) -> bool {
        if self.ensure_target().is_err() {
            return false;
        }
        let Some(ref rt) = self.target else {
            return false;
        };
        let rc = RECT {
            left: 0,
            top: 0,
            right: width_px as i32,
            bottom: height_px as i32,
        };
        // SAFETY: Binds `hdc` for the duration of `BeginDraw..EndDraw`.
        if unsafe { rt.BindDC(hdc, &raw const rc) }.is_err() {
            self.discard_resources();
            return false;
        }
        // SAFETY: Paired with `end_draw`.
        unsafe {
            rt.SetDpi(self.dpi, self.dpi);
            rt.BeginDraw();
            let c = clear.d2d();
            rt.Clear(Some(&raw const c));
        }
        true
    }

    pub fn end_draw(&mut self) {
        let Some(ref rt) = self.target else {
            return;
        };
        // SAFETY: Ends the active `BeginDraw` batch; discards resources on device loss.
        if unsafe { rt.EndDraw(None, None) }.is_err() {
            self.discard_resources();
        }
    }

    fn set_color(
        &self,
        color: D2D1_COLOR_F,
    ) -> Option<(&ID2D1DCRenderTarget, &ID2D1SolidColorBrush)> {
        let rt = self.target.as_ref()?;
        let brush = self.brush.as_ref()?;
        // SAFETY: Valid solid-color brush on the active render target.
        unsafe {
            brush.SetColor(&raw const color);
        }
        Some((rt, brush))
    }

    pub fn push_clip(&self, rect: RectF) {
        let Some(ref rt) = self.target else {
            return;
        };
        let d2d = rect.d2d();
        // SAFETY: Paired with `pop_clip` inside the active `BeginDraw..EndDraw` batch.
        unsafe {
            rt.PushAxisAlignedClip(&raw const d2d, D2D1_ANTIALIAS_MODE_PER_PRIMITIVE);
        }
    }

    pub fn pop_clip(&self) {
        let Some(ref rt) = self.target else {
            return;
        };
        // SAFETY: Matches a preceding `push_clip`.
        unsafe {
            rt.PopAxisAlignedClip();
        }
    }

    pub fn fill_rect(&self, rect: RectF, color: D2D1_COLOR_F) {
        let Some((rt, brush)) = self.set_color(color) else {
            return;
        };
        let d2d = rect.d2d();
        // SAFETY: Active D2D draw call.
        unsafe {
            rt.FillRectangle(&raw const d2d, brush);
        }
    }

    pub fn stroke_rect(&self, rect: RectF, stroke_width: f32, color: D2D1_COLOR_F) {
        let Some((rt, brush)) = self.set_color(color) else {
            return;
        };
        let inset = stroke_width * 0.5;
        let d2d = rect.inset(inset, inset).d2d();
        // SAFETY: Active D2D draw call.
        unsafe {
            rt.DrawRectangle(&raw const d2d, brush, stroke_width, None);
        }
    }

    pub fn fill_rounded_rect(&self, rect: RectF, radius: f32, color: D2D1_COLOR_F) {
        let Some((rt, brush)) = self.set_color(color) else {
            return;
        };
        let rr = D2D1_ROUNDED_RECT {
            rect: rect.d2d(),
            radiusX: radius,
            radiusY: radius,
        };
        // SAFETY: Active D2D draw call.
        unsafe {
            rt.FillRoundedRectangle(&raw const rr, brush);
        }
    }

    pub fn stroke_rounded_rect(
        &self,
        rect: RectF,
        radius: f32,
        stroke_width: f32,
        color: D2D1_COLOR_F,
    ) {
        let Some((rt, brush)) = self.set_color(color) else {
            return;
        };
        let inset = stroke_width * 0.5;
        let rr = D2D1_ROUNDED_RECT {
            rect: rect.inset(inset, inset).d2d(),
            radiusX: radius,
            radiusY: radius,
        };
        // SAFETY: Active D2D draw call.
        unsafe {
            rt.DrawRoundedRectangle(&raw const rr, brush, stroke_width, None);
        }
    }

    pub fn draw_line(&self, x0: f32, y0: f32, x1: f32, y1: f32, width: f32, color: D2D1_COLOR_F) {
        let Some((rt, brush)) = self.set_color(color) else {
            return;
        };
        // SAFETY: Active D2D draw call.
        unsafe {
            rt.DrawLine(
                Vector2 { X: x0, Y: y0 },
                Vector2 { X: x1, Y: y1 },
                brush,
                width,
                None,
            );
        }
    }

    pub fn fill_circle(&self, cx: f32, cy: f32, radius: f32, color: D2D1_COLOR_F) {
        let Some((rt, brush)) = self.set_color(color) else {
            return;
        };
        let ell = D2D1_ELLIPSE {
            point: Vector2 { X: cx, Y: cy },
            radiusX: radius,
            radiusY: radius,
        };
        // SAFETY: Active D2D draw call.
        unsafe {
            rt.FillEllipse(&raw const ell, brush);
        }
    }

    pub fn draw_text(
        &self,
        text: &str,
        rect: RectF,
        style: TextStyle,
        align: TextAlign,
        v_center: bool,
        color: D2D1_COLOR_F,
    ) {
        let Some((rt, brush)) = self.set_color(color) else {
            return;
        };
        let fmt = self.fonts.format(style);
        let wide: Vec<u16> = text.encode_utf16().collect();
        let h_align: DWRITE_TEXT_ALIGNMENT = match align {
            TextAlign::Left => DWRITE_TEXT_ALIGNMENT_LEADING,
            TextAlign::Center => DWRITE_TEXT_ALIGNMENT_CENTER,
            TextAlign::Right => DWRITE_TEXT_ALIGNMENT_TRAILING,
        };
        let p_align: DWRITE_PARAGRAPH_ALIGNMENT = if v_center {
            DWRITE_PARAGRAPH_ALIGNMENT_CENTER
        } else {
            DWRITE_PARAGRAPH_ALIGNMENT_NEAR
        };
        let d2d_rect = rect.d2d();
        // SAFETY: Valid DirectWrite text format and active D2D render target.
        unsafe {
            let _ = fmt.SetTextAlignment(h_align);
            let _ = fmt.SetParagraphAlignment(p_align);
            rt.DrawText(
                &wide,
                fmt,
                &raw const d2d_rect,
                brush,
                D2D1_DRAW_TEXT_OPTIONS_CLIP,
                windows::Win32::Graphics::DirectWrite::DWRITE_MEASURING_MODE_NATURAL,
            );
        }
    }

    pub fn measure_terminal_cell(&self) -> (f32, f32) {
        let fmt = self.fonts.terminal_format(false, false);
        let sample: Vec<u16> = "MMMMMMMMMM".encode_utf16().collect();
        // SAFETY: DirectWrite layout measurement for monospace cell advance and line height.
        unsafe {
            if let Ok(layout) = self.dwrite.CreateTextLayout(&sample, fmt, 1000.0, 100.0) {
                let mut metrics = Default::default();
                if layout.GetMetrics(&raw mut metrics).is_ok() {
                    let cell_w = (metrics.widthIncludingTrailingWhitespace / 10.0).max(6.0);
                    let cell_h = (metrics.height + 2.0).ceil().max(14.0);
                    return (cell_w, cell_h);
                }
            }
        }
        (7.8, 17.0)
    }

    pub fn draw_terminal_run(
        &self,
        text: &str,
        rect: RectF,
        bold: bool,
        italic: bool,
        color: D2D1_COLOR_F,
    ) {
        let Some((rt, brush)) = self.set_color(color) else {
            return;
        };
        let fmt = self.fonts.terminal_format(bold, italic);
        let wide: Vec<u16> = text.encode_utf16().collect();
        let d2d_rect = rect.d2d();
        // SAFETY: Valid DirectWrite terminal text format and active D2D render target.
        unsafe {
            rt.DrawText(
                &wide,
                fmt,
                &raw const d2d_rect,
                brush,
                D2D1_DRAW_TEXT_OPTIONS_CLIP,
                windows::Win32::Graphics::DirectWrite::DWRITE_MEASURING_MODE_NATURAL,
            );
        }
    }

    pub fn measure_text_width(&self, text: &str, style: TextStyle) -> f32 {
        let fmt = self.fonts.format(style);
        let wide: Vec<u16> = text.encode_utf16().collect();
        // SAFETY: DirectWrite layout measurement.
        unsafe {
            let Ok(layout) = self.dwrite.CreateTextLayout(&wide, fmt, 4096.0, 100.0) else {
                return (text.len() as f32) * 7.5;
            };
            let mut metrics = Default::default();
            if layout.GetMetrics(&raw mut metrics).is_ok() {
                metrics.widthIncludingTrailingWhitespace
            } else {
                (text.len() as f32) * 7.5
            }
        }
    }

    /// Blits the latest guest framebuffer from `viewport` inside `bounds_dip`.
    ///
    /// Returns `false` if no guest video frame has been presented yet.
    pub fn draw_guest_frame(
        &mut self,
        slug: &str,
        viewport: &DisplayViewport,
        bounds_dip: RectF,
        scale_mode: ScaleMode,
        filter_mode: FilterMode,
    ) -> bool {
        let seq = viewport.latest_seq();
        if seq == 0 {
            return false;
        }
        let needs_upload =
            self.guest_slug != slug || self.guest_seq != seq || self.guest_bitmap.is_none();
        if needs_upload {
            let mut uploaded: Option<(u32, u32, u64)> = None;
            viewport.with_latest_frame(|fb, cur_seq| {
                if fb.width == 0 || fb.height == 0 {
                    return;
                }
                let expected = (fb.width as usize) * (fb.height as usize) * 4;
                if fb.pixels.len() < expected {
                    return;
                }
                self.bgra_scratch.clear();
                self.bgra_scratch.reserve(expected);
                for &[r, g, b, _a] in fb.pixels[..expected].as_chunks::<4>().0 {
                    self.bgra_scratch.extend_from_slice(&[b, g, r, 0xFF]);
                }
                uploaded = Some((fb.width, fb.height, cur_seq));
            });

            if let Some((fw, fh, cur_seq)) = uploaded {
                let pitch = fw * 4;
                let reuse_ok = match &self.guest_bitmap {
                    Some((bmp, bw, bh)) if *bw == fw && *bh == fh => {
                        // SAFETY: `bgra_scratch` contains `fw * fh * 4` bytes matching `pitch`.
                        unsafe {
                            bmp.CopyFromMemory(None, self.bgra_scratch.as_ptr().cast(), pitch)
                                .is_ok()
                        }
                    }
                    _ => false,
                };
                if !reuse_ok {
                    let Some(ref rt) = self.target else {
                        return false;
                    };
                    let props = D2D1_BITMAP_PROPERTIES {
                        pixelFormat: D2D1_PIXEL_FORMAT {
                            format: DXGI_FORMAT_B8G8R8A8_UNORM,
                            alphaMode: D2D1_ALPHA_MODE_IGNORE,
                        },
                        dpiX: 96.0,
                        dpiY: 96.0,
                    };
                    let size = D2D_SIZE_U {
                        width: fw,
                        height: fh,
                    };
                    // SAFETY: `bgra_scratch` contains `fw * fh * 4` bytes matching `pitch`.
                    let Ok(bmp) = (unsafe {
                        rt.CreateBitmap(
                            size,
                            Some(self.bgra_scratch.as_ptr().cast()),
                            pitch,
                            &raw const props,
                        )
                    }) else {
                        return false;
                    };
                    self.guest_bitmap = Some((bmp, fw, fh));
                }
                self.guest_slug.clear();
                self.guest_slug.push_str(slug);
                self.guest_seq = cur_seq;
            }
        }

        let Some((ref bitmap, gw, gh)) = self.guest_bitmap else {
            return false;
        };
        let Some(ref rt) = self.target else {
            return false;
        };

        let scale = self.dpi_scale();
        let area_w_px = (bounds_dip.w * scale).round().max(1.0) as u32;
        let area_h_px = (bounds_dip.h * scale).round().max(1.0) as u32;
        let dest_px = compute_picture_rect(area_w_px, area_h_px, gw, gh, scale_mode);
        let nearest = should_use_nearest(dest_px, gw, gh, filter_mode);
        let interp = if nearest {
            D2D1_BITMAP_INTERPOLATION_MODE_NEAREST_NEIGHBOR
        } else {
            D2D1_BITMAP_INTERPOLATION_MODE_LINEAR
        };

        let dest = RectF::new(
            bounds_dip.x + (dest_px.x as f32) / scale,
            bounds_dip.y + (dest_px.y as f32) / scale,
            (dest_px.width as f32) / scale,
            (dest_px.height as f32) / scale,
        )
        .d2d();

        // SAFETY: Valid D2D bitmap bound to the active render target.
        unsafe {
            rt.DrawBitmap(bitmap, Some(&raw const dest), 1.0, interp, None);
        }
        true
    }

    /// Draws a cached PNG file fitted inside `bounds` (preserving aspect ratio).
    pub fn draw_cached_png(&mut self, path: &Path, bounds: RectF) -> bool {
        if !self.png_cache.contains_key(path) {
            let loaded = self.load_png_bitmap(path);
            self.png_cache.insert(path.to_path_buf(), loaded);
        }
        let Some(Some((bitmap, bw, bh))) = self.png_cache.get(path) else {
            return false;
        };
        let Some(ref rt) = self.target else {
            return false;
        };
        let aspect = (*bw.max(&1) as f32) / (*bh.max(&1) as f32);
        let mut dw = bounds.w;
        let mut dh = dw / aspect;
        if dh > bounds.h {
            dh = bounds.h;
            dw = dh * aspect;
        }
        let dest = RectF::new(
            bounds.x + (bounds.w - dw) * 0.5,
            bounds.y + (bounds.h - dh) * 0.5,
            dw,
            dh,
        )
        .d2d();
        // SAFETY: Valid D2D bitmap belonging to the active render target.
        unsafe {
            rt.DrawBitmap(
                bitmap,
                Some(&raw const dest),
                1.0,
                D2D1_BITMAP_INTERPOLATION_MODE_LINEAR,
                None,
            );
        }
        true
    }

    fn load_png_bitmap(&self, path: &Path) -> Option<(ID2D1Bitmap, u32, u32)> {
        let rt = self.target.as_ref()?;
        let (w, h, rgba) = decode_rgba_png(path).ok()?;
        let mut bgra = Vec::with_capacity(rgba.len());
        for &[r, g, b, a] in rgba.as_chunks::<4>().0 {
            bgra.extend_from_slice(&[b, g, r, a]);
        }
        let props = D2D1_BITMAP_PROPERTIES {
            pixelFormat: D2D1_PIXEL_FORMAT {
                format: DXGI_FORMAT_B8G8R8A8_UNORM,
                alphaMode: D2D1_ALPHA_MODE_PREMULTIPLIED,
            },
            dpiX: 96.0,
            dpiY: 96.0,
        };
        let size = D2D_SIZE_U {
            width: w,
            height: h,
        };
        // SAFETY: `bgra` has `w * h * 4` bytes matching pitch `w * 4`.
        let bmp = unsafe {
            rt.CreateBitmap(size, Some(bgra.as_ptr().cast()), w * 4, &raw const props)
                .ok()?
        };
        Some((bmp, w, h))
    }
}
