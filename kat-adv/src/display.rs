//! Cardputer-ADV ST7789 LCD (240×135) over SPI2, themed to look like the original
//! KAT (KaraZajac/KAT): a ratatui/crossterm terminal UI with a cyan selection
//! highlight (black-on-cyan), a Captures list, a detail panel and a Status bar.
//!
//! We can't run ratatui on bare metal, so this reproduces KAT's *visual language*
//! directly with embedded-graphics: the cyan accent (`ui::theme::HIGHLIGHT`),
//! section captions and dividers standing in for ratatui's titled `Block`s, the
//! `#03 · 1/3` capture-position readout from `ui::status_bar`, and a green/red
//! Status line. Modal overlays (Settings, Actions, Details, Help) are outlined
//! cyan boxes.
//!
//! Display SPI2: SCK GPIO36, MOSI GPIO35, CS GPIO37, DC GPIO34, RST GPIO33,
//! backlight GPIO38 (driven full-on).

use embedded_graphics::{
    mono_font::{ascii::FONT_6X10, MonoTextStyle},
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, PrimitiveStyleBuilder, Rectangle},
    text::{Baseline, Text},
};
use embedded_hal_bus::spi::{ExclusiveDevice, NoDelay};
use esp_hal::{
    delay::Delay,
    gpio::{Level, Output, OutputConfig},
    peripherals::{GPIO33, GPIO34, GPIO35, GPIO36, GPIO37, GPIO38, SPI2},
    spi::{
        master::{Config as SpiConfig, Spi},
        Mode,
    },
    time::Rate,
    Blocking,
};
use mipidsi::{
    interface::SpiInterface,
    models::ST7789,
    options::{ColorInversion, Orientation, Rotation},
    Builder,
};
use static_cell::StaticCell;

const WIDTH: i32 = 240;
const HEIGHT: i32 = 135;
const PANEL_OFFSET: (u16, u16) = (52, 40);
const CW: i32 = 6; // FONT_6X10 cell width
const COLS: usize = (WIDTH / CW) as usize; // 40

// ---- KAT palette (src/ui/theme.rs: HIGHLIGHT = black on cyan, bold) ----
const BG: Rgb565 = Rgb565::BLACK;
const FG: Rgb565 = Rgb565::new(26, 52, 26); // soft white (terminal default fg)
const CYAN: Rgb565 = Rgb565::CYAN; // the KAT accent
const DIM: Rgb565 = Rgb565::new(10, 22, 12); // dividers, idle hints
const GREEN: Rgb565 = Rgb565::new(4, 56, 12); // status messages
const RED: Rgb565 = Rgb565::new(31, 10, 8); // errors
const SELFG: Rgb565 = Rgb565::BLACK; // text on the cyan highlight

type DisplaySpi = ExclusiveDevice<Spi<'static, Blocking>, Output<'static>, NoDelay>;
type Lcd = mipidsi::Display<SpiInterface<'static, DisplaySpi, Output<'static>>, ST7789, Output<'static>>;

/// One row of the captures list.
pub struct Row<'a> {
    pub id: u32,
    pub name: &'a str,
    pub info: &'a str,
    pub star: bool,
}

/// Everything the home screen draws, assembled by the app each frame.
pub struct MainView<'a> {
    pub freq: &'a str,
    pub preset: &'a str,
    pub rx_on: bool,
    pub rows: &'a [Row<'a>],
    pub sel: usize,
    pub scroll: usize,
    pub shown: usize,
    pub total: usize,
    pub sort: &'a str,
    pub filter: Option<&'a str>,
    pub detail: &'a [&'a str],
    pub status: &'a str,
    pub status_err: bool,
    pub hint: &'a str,
}

pub const LIST_ROWS: usize = 5;

// Vertical layout (pixel baselines / line positions).
const Y_TITLE: i32 = 1;
const Y_DIV1: i32 = 12;
const Y_CAP: i32 = 14;
const Y_LIST0: i32 = 26;
const ROW_H: i32 = 11;
const Y_DIV2: i32 = 82;
const Y_DET0: i32 = 85;
const Y_DIV3: i32 = 107;
const Y_STATUS: i32 = 109;
const Y_HINT: i32 = 121;

pub struct Screen {
    lcd: Lcd,
}

#[allow(clippy::too_many_arguments)]
impl Screen {
    pub fn new(
        spi2: SPI2<'static>,
        sck: GPIO36<'static>,
        mosi: GPIO35<'static>,
        cs: GPIO37<'static>,
        dc: GPIO34<'static>,
        rst: GPIO33<'static>,
        bl: GPIO38<'static>,
    ) -> Self {
        static BUFFER: StaticCell<[u8; 512]> = StaticCell::new();

        let _backlight = Output::new(bl, Level::High, OutputConfig::default());
        let dc = Output::new(dc, Level::Low, OutputConfig::default());
        let reset = Output::new(rst, Level::High, OutputConfig::default());
        let cs = Output::new(cs, Level::High, OutputConfig::default());

        let spi = Spi::new(
            spi2,
            SpiConfig::default().with_frequency(Rate::from_mhz(40)).with_mode(Mode::_0),
        )
        .unwrap()
        .with_sck(sck)
        .with_mosi(mosi);

        let device = ExclusiveDevice::new_no_delay(spi, cs).unwrap();
        let interface = SpiInterface::new(device, dc, BUFFER.init([0; 512]));
        let lcd = Builder::new(ST7789, interface)
            .reset_pin(reset)
            .display_size(HEIGHT as u16, WIDTH as u16)
            .display_offset(PANEL_OFFSET.0, PANEL_OFFSET.1)
            .orientation(Orientation::new().rotate(Rotation::Deg90))
            .invert_colors(ColorInversion::Inverted)
            .init(&mut Delay::new())
            .unwrap();

        let mut s = Self { lcd };
        let _ = s.lcd.clear(BG);
        s
    }

    // ---- primitives ----
    fn t(&mut self, x: i32, y: i32, s: &str, c: Rgb565) {
        let st = MonoTextStyle::new(&FONT_6X10, c);
        let _ = Text::with_baseline(s, Point::new(x, y), st, Baseline::Top).draw(&mut self.lcd);
    }
    fn fill(&mut self, x: i32, y: i32, w: i32, h: i32, c: Rgb565) {
        if w <= 0 || h <= 0 {
            return;
        }
        let _ = Rectangle::new(Point::new(x, y), Size::new(w as u32, h as u32))
            .into_styled(PrimitiveStyle::with_fill(c))
            .draw(&mut self.lcd);
    }
    fn hline(&mut self, y: i32, c: Rgb565) {
        self.fill(0, y, WIDTH, 1, c);
    }
    fn border(&mut self, x: i32, y: i32, w: i32, h: i32, c: Rgb565) {
        let _ = Rectangle::new(Point::new(x, y), Size::new(w as u32, h as u32))
            .into_styled(PrimitiveStyleBuilder::new().stroke_color(c).stroke_width(1).build())
            .draw(&mut self.lcd);
    }

    fn clear(&mut self) {
        let _ = self.lcd.clear(BG);
    }

    /// Right-aligned text ending at `right` px.
    fn t_right(&mut self, right: i32, y: i32, s: &str, c: Rgb565) {
        let x = right - s.chars().count() as i32 * CW;
        self.t(x.max(0), y, s, c);
    }

    // ---- the KAT home screen: title · Captures list · detail · Status ----
    pub fn main_view(&mut self, v: &MainView) {
        self.clear();

        // Title line: "KAT" accent + freq/preset, RX state on the right.
        self.t(2, Y_TITLE, "KAT", CYAN);
        self.t(2 + 4 * CW, Y_TITLE, &alloc::format!("{} {}", v.freq, v.preset), FG);
        if v.rx_on {
            self.fill(WIDTH - 34, Y_TITLE + 2, 6, 6, CYAN);
            self.t_right(WIDTH - 2, Y_TITLE, "RX", CYAN);
        } else {
            self.t_right(WIDTH - 2, Y_TITLE, "idle", DIM);
        }
        self.hline(Y_DIV1, CYAN);

        // Captures caption (like a ratatui block title) + position on the right.
        let mut cap = alloc::format!("Captures \u{b7} {}", v.shown);
        if let Some(f) = v.filter {
            cap.push_str(&alloc::format!(" \u{bb}{f}"));
        }
        cap.push_str(&alloc::format!(" \u{b7} {}", v.sort));
        self.t(2, Y_CAP, &cap, CYAN);
        if !v.rows.is_empty() {
            // position readout (status_bar.rs: " #07 · 3/15 ")
            let pos = alloc::format!("#{:02} \u{b7} {}/{}", v.rows[v.sel].id, v.sel + 1, v.shown);
            self.t_right(WIDTH - 2, Y_CAP, &pos, DIM);
        }

        // List rows (5 visible), selected row = solid cyan bar, black text.
        if v.rows.is_empty() {
            self.t(8, Y_LIST0 + ROW_H, "No captures \u{2014} press r to receive", DIM);
        } else {
            for i in 0..LIST_ROWS {
                let idx = v.scroll + i;
                if idx >= v.rows.len() {
                    break;
                }
                let r = &v.rows[idx];
                let y = Y_LIST0 + i as i32 * ROW_H;
                let star = if r.star { "\u{2605}" } else { " " };
                // name padded, info right-aligned within the row
                let line = fit_row(r.id, star, r.name, r.info);
                if idx == v.sel {
                    self.fill(1, y - 1, WIDTH - 2, ROW_H, CYAN);
                    self.t(4, y, &line, SELFG);
                } else {
                    self.t(4, y, &line, FG);
                }
            }
        }

        self.hline(Y_DIV2, DIM);
        // Detail panel (2 lines).
        for (i, d) in v.detail.iter().take(2).enumerate() {
            self.t(2, Y_DET0 + i as i32 * ROW_H, d, FG);
        }

        self.hline(Y_DIV3, CYAN);
        // Status bar: error (red) over status (green), else dim key-hints.
        if v.status.is_empty() {
            self.t(2, Y_STATUS, v.hint, DIM);
        } else {
            self.t(2, Y_STATUS, v.status, if v.status_err { RED } else { GREEN });
            self.t(2, Y_HINT, v.hint, DIM);
        }
    }

    /// A modal menu (Settings, Actions, Help) drawn as an outlined cyan box.
    pub fn overlay_menu(&mut self, title: &str, items: &[&str], sel: usize, footer: &str) {
        self.clear();
        let w = WIDTH - 16;
        let x = 8;
        let y = 8;
        let h = HEIGHT - 16;
        self.border(x, y, w, h, CYAN);
        // title straddling the top edge
        self.fill(x + 6, y - 1, (title.chars().count() as i32 + 2) * CW, 3, BG);
        self.t(x + 6, y - 4, &alloc::format!(" {title} "), CYAN);

        let mut ry = y + 8;
        for (i, it) in items.iter().enumerate() {
            if i == sel {
                self.fill(x + 3, ry - 1, w - 6, ROW_H, CYAN);
                self.t(x + 7, ry, it, SELFG);
            } else {
                self.t(x + 7, ry, it, FG);
            }
            ry += ROW_H;
        }
        // footer straddling the bottom edge
        self.fill(x + 6, y + h - 2, (footer.chars().count() as i32 + 2) * CW, 3, BG);
        self.t(x + 6, y + h - 5, &alloc::format!(" {footer} "), DIM);
    }

    /// A modal text panel (full capture Details) as an outlined cyan box.
    pub fn overlay_text(&mut self, title: &str, lines: &[&str], footer: &str) {
        self.clear();
        let w = WIDTH - 16;
        let x = 8;
        let y = 8;
        let h = HEIGHT - 16;
        self.border(x, y, w, h, CYAN);
        self.fill(x + 6, y - 1, (title.chars().count() as i32 + 2) * CW, 3, BG);
        self.t(x + 6, y - 4, &alloc::format!(" {title} "), CYAN);
        let mut ry = y + 7;
        for l in lines {
            self.t(x + 6, ry, l, FG);
            ry += ROW_H;
        }
        self.fill(x + 6, y + h - 2, (footer.chars().count() as i32 + 2) * CW, 3, BG);
        self.t(x + 6, y + h - 5, &alloc::format!(" {footer} "), DIM);
    }

    /// Repaint ONLY the bottom status region (no full-screen clear). Used for the
    /// live RX meter so updating it never blacks out the RMT capture window the
    /// way a full `main_view` redraw does.
    pub fn status_line(&mut self, status: &str, err: bool, hint: &str) {
        self.fill(0, Y_DIV3, WIDTH, HEIGHT - Y_DIV3, BG);
        self.hline(Y_DIV3, CYAN);
        if status.is_empty() {
            self.t(2, Y_STATUS, hint, DIM);
        } else {
            self.t(2, Y_STATUS, status, if err { RED } else { GREEN });
            self.t(2, Y_HINT, hint, DIM);
        }
    }

    /// RSSI frequency-scan screen: every band with a signal-strength bar, the
    /// peak highlighted in cyan (KAT's `:hop`/scan, as a handheld meter).
    pub fn scan_view(&mut self, labels: &[&str], rssi: &[i32], peak: usize) {
        self.clear();
        self.t(2, Y_TITLE, "FREQ SCAN", CYAN);
        self.t_right(WIDTH - 2, Y_TITLE, "hold fob", DIM);
        self.hline(Y_DIV1, CYAN);

        let n = labels.len().min(rssi.len()).min(12);
        for i in 0..n {
            let col = (i / 6) as i32;
            let rowi = (i % 6) as i32;
            let x = 4 + col * 118;
            let y = 20 + rowi * 13;
            let r = rssi[i];
            let is_peak = i == peak && r > -150;
            self.t(x, y, labels[i], if is_peak { CYAN } else { FG });
            let rs = if r <= -150 { alloc::string::String::from("--") } else { alloc::format!("{r}") };
            self.t_right(x + 108, y, &rs, DIM);
            let w = rssi_bar(r, 108);
            self.fill(x, y + 9, w, 2, if is_peak { CYAN } else { DIM });
        }

        self.hline(Y_DIV3, CYAN);
        if peak < rssi.len() && rssi[peak] > -150 {
            self.t(2, Y_STATUS, &alloc::format!("peak {} {}dBm", labels[peak], rssi[peak]), GREEN);
        } else {
            self.t(2, Y_STATUS, "scanning\u{2026}", DIM);
        }
        self.t(2, Y_HINT, "` back", DIM);
    }

    /// Fatal-panic screen: a red page naming the source file + line that panicked,
    /// drawn straight to the LCD from the panic handler (no alloc, since the panic
    /// may be an allocation failure). Replaces the silent FIFO-blocking "freeze".
    pub fn fatal(&mut self, file: &str, line: u32) {
        let _ = self.lcd.clear(Rgb565::new(12, 0, 0));
        self.t(2, 4, "!! KAT PANIC !!", Rgb565::WHITE);
        self.hline(18, Rgb565::WHITE);
        // basename only (full paths are too wide for 240px)
        let base = file.rsplit(['/', '\\']).next().unwrap_or(file);
        self.t(2, 26, base, CYAN);
        let mut buf = [0u8; 12];
        self.t(2, 44, "line ", FG);
        self.t(2 + 5 * CW, 44, u32_dec(line, &mut buf), CYAN);
        self.t(2, 74, "power-cycle to reboot", DIM);
        self.t(2, 90, "(photograph this screen)", DIM);
    }

    /// Boot splash.
    pub fn splash(&mut self, sub: &str) {
        self.clear();
        self.t(70, 44, "K A T", CYAN);
        self.t(30, 62, "Keyfob Analysis Toolkit", FG);
        self.t(40, 88, sub, DIM);
    }
}

/// Format a u32 as decimal into a stack buffer (no alloc — safe in a panic handler).
fn u32_dec(mut n: u32, buf: &mut [u8; 12]) -> &str {
    if n == 0 {
        buf[0] = b'0';
        return core::str::from_utf8(&buf[..1]).unwrap_or("0");
    }
    let mut i = buf.len();
    while n > 0 && i > 0 {
        i -= 1;
        buf[i] = b'0' + (n % 10) as u8;
        n /= 10;
    }
    core::str::from_utf8(&buf[i..]).unwrap_or("?")
}

/// Map an RSSI (dBm) to a bar width in px over a ~-110..-20 dBm range.
fn rssi_bar(r: i32, maxw: i32) -> i32 {
    let (lo, hi) = (-110, -20);
    let c = r.clamp(lo, hi);
    ((c - lo) * maxw / (hi - lo)).clamp(0, maxw)
}

/// Format one list row to the panel width: `#NN ★Name… info` with `info`
/// right-aligned (truncated name if it would collide).
fn fit_row(id: u32, star: &str, name: &str, info: &str) -> alloc::string::String {
    use alloc::string::String;
    let head = alloc::format!("#{id:02}{star}");
    let info_w = info.chars().count();
    // columns available for the name between head and the right-aligned info
    let avail = COLS.saturating_sub(head.chars().count() + 1 + info_w + 1);
    let mut name_t = String::new();
    for (i, c) in name.chars().enumerate() {
        if i >= avail {
            break;
        }
        name_t.push(c);
    }
    let used = head.chars().count() + 1 + name_t.chars().count();
    let pad = COLS.saturating_sub(used + info_w);
    let mut out = head;
    out.push(' ');
    out.push_str(&name_t);
    for _ in 0..pad {
        out.push(' ');
    }
    out.push_str(info);
    out
}
