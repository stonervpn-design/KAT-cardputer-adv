//! KAT for the M5Stack Cardputer-ADV (ESP32-S3).
//!
//! A standalone handheld port of KAT (KaraZajac/KAT) built on its decoder engine
//! (`kat-core`, 155 protocols) and themed to look and drive like the original
//! ratatui terminal UI:
//!
//!   • A live **Captures list** is the home screen — press `r` to receive and each
//!     decoded frame lands in the list (deduped), exactly as KAT works.
//!   • A **detail panel** shows the selected capture; `a`/Enter open the full
//!     Details and action menu; `Tab` the radio Settings; `/` filters; `s` sorts.
//!   • Cyan selection highlight, a `#03 · 1/3` position readout and a Status bar,
//!     mirroring KAT's `ui::theme`, `ui::status_bar` and captures list.
//!
//! Controls (KAT's own keys): `j`/`k` move · `Enter` actions · `a` details ·
//! `r` receive · `/` filter · `s` sort · `Tab` settings · `` ` ``=Esc · `?` help.
//!
//! Hardware: CC1101 on SPI3 (SCK40/MOSI14/MISO39, CS13, GDO0=GPIO5, read by RMT),
//! ST7789 on SPI2, TCA8418 keyboard on I2C0 (SDA8/SCL9).

#![no_std]
#![no_main]

extern crate alloc;

use alloc::{
    format,
    string::{String, ToString},
    vec::Vec,
};

mod cc1101;
mod display;
mod keyboard;

use display::{MainView, Row, Screen, LIST_ROWS};

use esp_backtrace as _;
use esp_hal::{
    clock::CpuClock,
    delay::Delay,
    gpio::{AnyPin, Flex, Level, Output, OutputConfig},
    main,
    rmt::{PulseCode, Rmt, RxChannelConfig, RxChannelCreator},
    rtc_cntl::{Rtc, Rwdt, RwdtStage},
    spi::{
        master::{Config as SpiConfig, Spi},
        Mode,
    },
    time::{Duration, Rate},
};
use esp_println::println;

use kat_core::{
    protocols::{Decode, DecodedSignal, ProtocolDecoder, ProtocolRegistry},
    radio::preset::{AM270, AM650, F2, F3, F4, FM12K, FM20K, FM238, FM476, HONDA1},
    radio::LevelDuration,
};

esp_bootloader_esp_idf::esp_app_desc!();

const HEAP_SIZE: usize = 220 * 1024; // 155 decoders each buffer pulses; 64K OOM'd (froze)
const MAX_CAPTURES: usize = 40;

/// Selectable bands (Hz, label) — KAT's common key-fob frequencies.
const FREQS: [(u32, &str); 12] = [
    (300_000_000, "300.00"),
    (303_875_000, "303.88"),
    (315_000_000, "315.00"),
    (330_000_000, "330.00"),
    (390_000_000, "390.00"),
    (418_000_000, "418.00"),
    (433_420_000, "433.42"),
    (433_920_000, "433.92"),
    (434_420_000, "434.42"),
    (438_900_000, "438.90"),
    (868_350_000, "868.35"),
    (915_000_000, "915.00"),
];
const DEFAULT_FREQ: usize = 7; // 433.92

/// Selectable modulations — KAT's preset names and register images.
struct Preset {
    name: &'static str,
    regs: &'static [u8],
}
const PRESETS: [Preset; 10] = [
    Preset { name: "AM650", regs: AM650.registers },
    Preset { name: "AM270", regs: AM270.registers },
    Preset { name: "FM238", regs: FM238.registers },
    Preset { name: "FM12K", regs: FM12K.registers },
    Preset { name: "Honda1", regs: HONDA1.registers },
    Preset { name: "F2", regs: F2.registers },
    Preset { name: "F3", regs: F3.registers },
    Preset { name: "FM476", regs: FM476.registers },
    Preset { name: "F4", regs: F4.registers },
    Preset { name: "FM20K", regs: FM20K.registers }, // Mercedes V0/V1 (±12.7kHz 2-FSK)
];
const DEFAULT_PRESET: usize = 7; // FM476 (the preset proven to decode on this board)

/// Presets auto-cycled in Auto AM/FM mode — ALL of them, so a held remote of any
/// modulation/deviation is tried against the right demod (protocols need a spread:
/// AM650 gates/fobs, FM476 Kia, F4 Ford, F3 PSA, F2 Mazda, Honda1 Honda, FM20K Merc).
/// Ordered by commonness so frequent protocols land first. Must cover EVERY preset any
/// protocol declares in info.rs, or that protocol can never be sliced/decoded.
const AUTO_SCAN: [usize; 10] = [7, 0, 8, 6, 5, 4, 9, 3, 1, 2];
// FM476, AM650, F4, F3, F2, Honda1, FM20K, FM12K, AM270, FM238
// Ordered so the modulations most car fobs / gates use are tried first: a single
// short press (really a burst of repeated frames) decodes within the first couple
// of presets instead of needing a long hold to reach the right one.
/// Auto AM/FM dwell (receive bursts per preset) before advancing, while a carrier
/// is present: short, so all four presets are tried against the remote's repeating
/// frames within ~1 s of holding it.
const AUTO_DWELL_FAST: u32 = 6;
/// RSSI (dBm) squelch: below this it's just band noise, so we do NOT capture —
/// otherwise a 2-FSK preset's slicer floods the RMT with continuous noise (p256),
/// drowning the decoders and stalling the loop. We only grab+decode a burst when a
/// real carrier is present (a remote held nearby), and stay responsive otherwise.
const SQUELCH_DBM: i32 = -85;

type RxChan = esp_hal::rmt::Channel<'static, esp_hal::Blocking, esp_hal::rmt::Rx>;

// KAT keys.
const K_DOWN: char = 'j';
const K_UP: char = 'k';
const K_ENTER: char = '\n';
const K_DETAILS: char = 'a';
const K_RX: char = 'r';
const K_FILTER: char = '/';
const K_SORT: char = 's';
const K_SCAN: char = 'f';
const K_TXTEST: char = 't';
const K_SETTINGS: char = '\t';
const K_ESC: char = '`';
const K_HELP: char = '?';
const K_LEFT: char = 'h'; // settings: decrease
const K_RIGHT: char = 'l'; // settings: increase
const K_BKSP: char = '\u{8}';

#[derive(Clone)]
struct Capture {
    id: u32,
    name: String,
    serial: Option<u32>,
    button: Option<u8>,
    counter: Option<u16>,
    crc: bool,
    data: u64,
    bits: usize,
    enc: bool,
    extra: Option<u64>,
    freq: usize,
    preset: usize,
}

#[derive(Clone, Copy, PartialEq)]
enum Sort {
    Arrival,
    Serial,
    Proto,
}
impl Sort {
    fn label(self) -> &'static str {
        match self {
            Sort::Arrival => "arr",
            Sort::Serial => "sn",
            Sort::Proto => "proto",
        }
    }
    fn next(self) -> Sort {
        match self {
            Sort::Arrival => Sort::Serial,
            Sort::Serial => Sort::Proto,
            Sort::Proto => Sort::Arrival,
        }
    }
}

#[derive(PartialEq)]
enum ScreenId {
    List,
    Settings,
    Action,
    Details,
    Help,
    Filter,
    Scan,
    TxTest,
    TxMenu,
}

struct App {
    captures: Vec<Capture>,
    next_id: u32,
    sel: usize,
    scroll: usize,
    rx_on: bool,
    freq: usize,
    preset: usize,
    sort: Sort,
    filter: Option<String>,
    filter_buf: String,
    status: String,
    status_err: bool,
    screen: ScreenId,
    menu_sel: usize,
    set_field: usize,
    pending_tx: bool,
    tx_button: u8,
    tx_next: bool,
    tx_btns: Vec<(u8, String)>,
    rx_bursts: u32,
    rx_pmax: usize,
    idle_ticks: u32,
    auto: bool,
    rx_preset: usize,
    auto_i: usize,
    switch_ctr: u32,
    scan_rssi: [i32; FREQS.len()],
    scan_band: usize,
    scan_peak: usize,
}

impl App {
    /// Capture indices passing the filter, in the chosen sort order.
    fn visible(&self) -> Vec<usize> {
        let mut v: Vec<usize> = (0..self.captures.len())
            .filter(|&i| match &self.filter {
                None => true,
                Some(f) => matches(&self.captures[i], f),
            })
            .collect();
        match self.sort {
            Sort::Arrival => {}
            Sort::Serial => v.sort_by_key(|&i| self.captures[i].serial.unwrap_or(u32::MAX)),
            Sort::Proto => v.sort_by(|&a, &b| self.captures[a].name.cmp(&self.captures[b].name)),
        }
        v
    }

    fn clamp(&mut self, vis_len: usize) {
        if vis_len == 0 {
            self.sel = 0;
            self.scroll = 0;
            return;
        }
        if self.sel >= vis_len {
            self.sel = vis_len - 1;
        }
        if self.sel < self.scroll {
            self.scroll = self.sel;
        } else if self.sel >= self.scroll + LIST_ROWS {
            self.scroll = self.sel + 1 - LIST_ROWS;
        }
    }

    fn push(&mut self, c: Capture) {
        // KAT ignore_duplicates: drop an identical decode already in the list.
        // Keyed on the changing fields too (serial/counter/button): a rolling-code
        // fob whose payload lives in counter (Kia/Ford/…) keeps the same `data`
        // each press, so data-only dedup would hide every repeat press.
        if self.captures.iter().any(|e| {
            e.name == c.name
                && e.data == c.data
                && e.serial == c.serial
                && e.counter == c.counter
                && e.button == c.button
        }) {
            return;
        }
        if self.captures.len() >= MAX_CAPTURES {
            self.captures.remove(0);
        }
        self.captures.push(c);
    }
}

fn matches(c: &Capture, f: &str) -> bool {
    let f = f.to_ascii_lowercase();
    if c.name.to_ascii_lowercase().contains(&f) {
        return true;
    }
    if let Some(s) = c.serial {
        if format!("{s:x}").contains(&f) {
            return true;
        }
    }
    false
}

/// Raw pointer to the LCD for the panic handler (set once in main, after Screen::new).
static mut PANIC_SCREEN: *mut Screen = core::ptr::null_mut();

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    let (file, line) = match info.location() {
        Some(l) => (l.file(), l.line()),
        None => ("unknown", 0),
    };
    // SAFETY: the panic handler runs only after normal execution has stopped, so there
    // is no concurrent &mut to the screen. The pointer is set once and never cleared.
    unsafe {
        let p = PANIC_SCREEN;
        if !p.is_null() {
            (*p).fatal(file, line);
        }
    }
    loop {
        core::hint::spin_loop();
    }
}

#[main]
fn main() -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let p = esp_hal::init(config);
    esp_alloc::heap_allocator!(size: HEAP_SIZE);
    let delay = Delay::new();

    // Hardware watchdog: if any single loop iteration ever wedges for >4s — a
    // blocking RMT receive on an edgeless carrier, a decoder stuck on garbage input,
    // an allocation stall — the chip resets itself instead of freezing dead. Enabled
    // just before the main loop (so one-time init isn't watched) and fed each pass.
    let mut rtc = Rtc::new(p.RTC_TIMER);

    println!("\n=== KAT for Cardputer-ADV (ESP32-S3) ===");
    let mut registry = ProtocolRegistry::new();
    let n_decoders = registry.names().len();
    println!("decoders: {n_decoders}");

    // ---- CC1101 bring-up with board auto-detect ----
    // The Hydra RF module and the M5Stack "CAP CC1101 & NFC" HAT (SKU U219) share
    // the SPI bus (SCK40 / MOSI14 / MISO39) but wire CS and GDO0 differently:
    //   Hydra  : CS = GPIO13, GDO0 = GPIO5
    //   M5 CAP : CS = GPIO5,  GDO0 = GPIO15, and an RF band switch RF_SW0 on GPIO13
    //            (high = 433 MHz; RF_SW1 isn't MCU-wired, so only the 433 band is
    //            guaranteed on the HAT).
    // Probe the Hydra CS first; if nothing answers, switch to the HAT wiring.
    let spi = Spi::new(
        // 4 MHz: CC1101 handles up to 6.5 MHz single-access; faster preset writes and
        // RSSI/strobe reads make the auto modulation-cycle sweep presets much quicker.
        p.SPI3,
        SpiConfig::default().with_frequency(Rate::from_mhz(4)).with_mode(Mode::_0),
    )
    .unwrap()
    .with_sck(p.GPIO40)
    .with_mosi(p.GPIO14)
    .with_miso(p.GPIO39);

    let rmt = Rmt::new(p.RMT, Rate::from_mhz(80)).unwrap();
    let rx_cfg = RxChannelConfig::default()
        .with_clk_divider(80)
        .with_idle_threshold(12_000)
        .with_filter_threshold(20);

    let is_cc = |v: u8| v == 0x14 || v == 0x04 || v == 0x17;

    // Probe 1: Hydra (CS = GPIO13, GDO0 = GPIO5).
    let mut radio = cc1101::Cc1101::new(
        spi,
        Output::new(p.GPIO13, Level::High, OutputConfig::default()),
    );
    radio.reset(|us| delay.delay_micros(us));
    let v_hydra = radio.version();
    println!("probe Hydra(CS13) v=0x{v_hydra:02X}");

    let (mut radio, mut channel, version, board) = if is_cc(v_hydra) {
        let ch: RxChan = rmt.channel4.configure_rx(&rx_cfg).unwrap().with_pin(p.GPIO5);
        (radio, ch, v_hydra, "Hydra")
    } else {
        // Probe 2: M5Stack CAP HAT (CS = GPIO5, GDO0 = GPIO15, RF_SW0 = GPIO13).
        let (spi, cs13) = radio.release();
        core::mem::drop(cs13); // free GPIO13 for RF_SW0
        let mut rfsw0 = Flex::new(unsafe { AnyPin::steal(13) });
        rfsw0.set_output_enable(true);
        rfsw0.set_high(); // RF_SW0 = 1 -> 433 MHz band
        core::mem::forget(rfsw0); // hold it high for the session
        let mut radio2 = cc1101::Cc1101::new(
            spi,
            Output::new(p.GPIO5, Level::High, OutputConfig::default()),
        );
        radio2.reset(|us| delay.delay_micros(us));
        let v_hat = radio2.version();
        println!("probe M5CAP(CS5) v=0x{v_hat:02X}");
        let ch: RxChan = rmt.channel4.configure_rx(&rx_cfg).unwrap().with_pin(p.GPIO15);
        (radio2, ch, v_hat, if is_cc(v_hat) { "M5CAP" } else { "none" })
    };
    println!("CC1101 board={board} version=0x{version:02X}");
    let cc_ok = is_cc(version);

    // Display on SPI2.
    let mut screen =
        Screen::new(p.SPI2, p.GPIO36, p.GPIO35, p.GPIO37, p.GPIO34, p.GPIO33, p.GPIO38);
    // Give the panic handler a handle to the LCD so a panic shows file:line on screen
    // instead of hanging in esp-backtrace's FIFO-blocked backtrace print (a "freeze").
    // `screen` lives for the rest of main() (which never returns), so the pointer stays
    // valid; the panic handler only dereferences it once execution has already stopped.
    unsafe {
        PANIC_SCREEN = &mut screen as *mut Screen;
    }
    screen.splash(&format!("{n_decoders} proto \u{b7} {board} v{version:02X}"));

    // Keyboard on I2C0.
    let mut kb = keyboard::Keyboard::new(p.I2C0, p.GPIO8, p.GPIO9);

    let mut data = [PulseCode::default(); 256]; // proven size; RMT RX via rx_wrap

    let mut app = App {
        captures: Vec::new(),
        next_id: 1,
        sel: 0,
        scroll: 0,
        rx_on: false, // KAT-style: idle at boot, press r to start receiving
        freq: DEFAULT_FREQ,
        preset: DEFAULT_PRESET,
        sort: Sort::Arrival,
        filter: None,
        filter_buf: String::new(),
        status: if cc_ok { "Press r to receive".to_string() } else { "WARN: no CC1101 detected".to_string() },
        status_err: !cc_ok,
        screen: ScreenId::List,
        menu_sel: 0,
        set_field: 0,
        pending_tx: false,
        tx_button: 1,
        tx_next: false,
        tx_btns: Vec::new(),
        rx_bursts: 0,
        rx_pmax: 0,
        idle_ticks: 0,
        auto: true,
        rx_preset: DEFAULT_PRESET,
        auto_i: 0,
        switch_ctr: 0,
        scan_rssi: [-200; FREQS.len()],
        scan_band: 0,
        scan_peak: 0,
    };

    // show splash briefly, then draw the list
    delay.delay_micros(900_000);
    // Arm the radio now so receive is live from boot (rx_on defaulted on).
    if app.rx_on {
        app.rx_preset = if app.auto { AUTO_SCAN[0] } else { app.preset };
        arm(&mut radio, &app);
        println!("armed {} {} marcstate=0x{:02X} in_rx={}",
            FREQS[app.freq].1, PRESETS[app.rx_preset].name, radio.marcstate(), radio.in_rx());
    }
    // Arm the watchdog now that all bring-up is done.
    rtc.rwdt.set_timeout(RwdtStage::Stage0, Duration::from_millis(4000));
    rtc.rwdt.enable();

    let mut dirty = true;
    // Pulse accumulator: a 2-FSK fob transmits a continuous carrier (no RF silence),
    // so the CC1101 streams data the whole time and a single 256-code RMT read only
    // ever grabs a truncated mid-slice (p256 = buffer full, never a framed burst).
    // We append every read while the carrier is up, then decode the WHOLE stream with
    // process_signal_stream when it drops — exactly the proven round-trip path.
    let mut acc: Vec<LevelDuration> = Vec::with_capacity(4096);
    const ACC_MAX: usize = 320; // small chunk = fast preset cycling (~1 RMT read, 2-3 frames)

    loop {
        rtc.rwdt.feed(); // pet the watchdog each pass; a wedged pass (>4s) reboots us
        if dirty {
            render(&mut screen, &app, version);
            dirty = false;
        }

        // A queued transmit (from the action menu): re-encode + key the CC1101.
        if app.pending_tx {
            app.pending_tx = false;
            do_transmit(&mut app, &registry, &mut radio, &delay);
            dirty = true;
        }

        // TX test: key a 433.92 OOK square wave in ~300 ms bursts until stopped.
        if app.screen == ScreenId::TxTest {
            if let Some(k) = kb.poll() {
                dirty |= handle_key(&mut app, &mut radio, k);
            } else {
                // chip is already in TX (entered on 't'); drive GDO0/GPIO5.
                let mut pin = Flex::new(unsafe { AnyPin::steal(5) });
                pin.apply_output_config(&OutputConfig::default());
                pin.set_input_enable(false);
                pin.set_output_enable(true);
                for _ in 0..250 {
                    pin.set_high();
                    delay.delay_micros(600);
                    pin.set_low();
                    delay.delay_micros(600);
                }
                pin.set_low();
                pin.set_output_enable(false);
                pin.set_input_enable(true);
                core::mem::forget(pin);
            }
        // RSSI frequency scan: sweep one band per iteration, poll keys between.
        } else if app.screen == ScreenId::Scan {
            if let Some(k) = kb.poll() {
                dirty |= handle_key(&mut app, &mut radio, k);
            } else {
                let b = app.scan_band;
                radio.set_freq(FREQS[b].0);
                delay.delay_micros(2500);
                app.scan_rssi[b] = radio.rssi_dbm();
                app.scan_band = (b + 1) % FREQS.len();
                if app.scan_band == 0 {
                    let mut peak = 0;
                    let mut best = i32::MIN;
                    for (i, &r) in app.scan_rssi.iter().enumerate() {
                        if r > best {
                            best = r;
                            peak = i;
                        }
                    }
                    app.scan_peak = peak;
                    dirty = true;
                }
            }
        // Live receive, RSSI-SQUELCHED: only capture when a real carrier is present.
        } else if app.screen == ScreenId::List && app.rx_on {
            if let Some(k) = kb.poll() {
                dirty |= handle_key(&mut app, &mut radio, k);
            } else {
                let (hz, _) = FREQS[app.freq];
                let rssi = radio.rssi_dbm();
                if rssi >= SQUELCH_DBM {
                    // --- Carrier present: grab a burst and try to decode it. ---
                    // New press after a real release (not a brief inter-frame gap):
                    // restart the auto sweep at the most-common preset so every press
                    // begins at FM476 and sweeps consistently, instead of starting on
                    // whatever random preset the previous press left us cycled to.
                    if app.auto && app.idle_ticks > 25 {
                        app.auto_i = 0;
                        app.rx_preset = AUTO_SCAN[0];
                        arm_mod(&mut radio, &app);
                        acc.clear();
                    }
                    app.idle_ticks = 0;

                    // CRITICAL: don't start the blocking RMT receive unless GDO0 is
                    // actually toggling. A constant-amplitude FSK carrier demodulated by
                    // an OOK preset (AM650/AM270) drives GDO0 to a STEADY level — the RMT
                    // then waits forever for an idle gap that never comes and the watchdog
                    // reboots ("reboots on capture"). If the line is steady, treat this
                    // preset as wrong: in auto advance to the next, in manual just wait.
                    if !gdo0_has_edges(&delay) {
                        if app.auto {
                            app.auto_i = (app.auto_i + 1) % AUTO_SCAN.len();
                            app.rx_preset = AUTO_SCAN[app.auto_i];
                            arm_mod(&mut radio, &app);
                            acc.clear();
                        }
                        let msg = alloc::format!(
                            "{} {}dBm \u{b7} no edges (wrong mod?)",
                            PRESETS[app.rx_preset].name, rssi
                        );
                        screen.status_line(&msg, false, "hold fob \u{b7} ` back");
                        continue;
                    }

                    for x in data.iter_mut() {
                        *x = PulseCode::default();
                    }
                    let count = match channel.receive(&mut data) {
                        Ok(txn) => match txn.wait() {
                            Ok((c, ch)) => {
                                channel = ch;
                                c
                            }
                            Err((_, ch)) => {
                                channel = ch;
                                0
                            }
                        },
                        Err((_, ch)) => {
                            channel = ch;
                            0
                        }
                    };
                    app.rx_bursts = app.rx_bursts.wrapping_add(1);
                    // Append this read's pulses to the accumulator (whole transmission),
                    // but stop at ACC_MAX so the decode that follows stays bounded/fast.
                    for i in 0..count {
                        if acc.len() >= ACC_MAX {
                            break;
                        }
                        let code = data[i];
                        let l1 = code.length1();
                        if l1 == 0 {
                            break;
                        }
                        acc.push(LevelDuration::new(matches!(code.level1(), Level::High), l1 as u32));
                        let l2 = code.length2();
                        if l2 == 0 {
                            break;
                        }
                        acc.push(LevelDuration::new(matches!(code.level2(), Level::High), l2 as u32));
                    }
                    if acc.len() > app.rx_pmax {
                        app.rx_pmax = acc.len();
                    }
                    let msg = alloc::format!(
                        "{} {}dBm CAPTURING p{} #{}",
                        PRESETS[app.rx_preset].name, rssi, acc.len(), app.rx_bursts
                    );
                    screen.status_line(&msg, false, "hold fob \u{b7} ` back");
                    // Full chunk: decode it under the current preset, then clear. If it
                    // didn't decode and we're auto-cycling, advance the modulation now —
                    // otherwise a continuous carrier (ambient noise, or a held fob) that
                    // never drops below squelch would pin us on one preset forever.
                    if acc.len() >= ACC_MAX {
                        let pname = PRESETS[app.rx_preset].name;
                        let got = decode_stream(&mut app, &mut registry, &acc, hz, pname, &mut rtc.rwdt);
                        acc.clear();
                        if got {
                            dirty = true;
                        } else if app.auto {
                            app.auto_i = (app.auto_i + 1) % AUTO_SCAN.len();
                            app.rx_preset = AUTO_SCAN[app.auto_i];
                            arm_mod(&mut radio, &app);
                        }
                    }
                } else {
                    // --- Carrier dropped. If we accumulated a transmission, decode the
                    // whole stream now (process_signal_stream: reset→feed all→flush). ---
                    if !acc.is_empty() {
                        let pname = PRESETS[app.rx_preset].name;
                        let got = decode_stream(&mut app, &mut registry, &acc, hz, pname, &mut rtc.rwdt);
                        acc.clear();
                        if got {
                            dirty = true; // a capture arrived: full redraw to show it
                        } else if app.auto {
                            // Nothing decoded this press: try the next modulation next time.
                            app.auto_i = (app.auto_i + 1) % AUTO_SCAN.len();
                            app.rx_preset = AUTO_SCAN[app.auto_i];
                            arm_mod(&mut radio, &app);
                        }
                    }
                    // Stay responsive and show an idle meter now and then.
                    app.idle_ticks = app.idle_ticks.wrapping_add(1);
                    if app.idle_ticks % 64 == 0 {
                        let msg = alloc::format!(
                            "RX {} {}dBm \u{b7} hold a remote",
                            PRESETS[app.rx_preset].name, rssi
                        );
                        screen.status_line(&msg, false, "r stop \u{b7} / \u{b7} f \u{b7} Tab \u{b7} ?");
                    }
                    delay.delay_micros(4000);
                }
            }
        } else if let Some(k) = kb.poll() {
            dirty |= handle_key(&mut app, &mut radio, k);
        } else {
            delay.delay_micros(8000);
        }
    }
}

/// Sample GDO0 (GPIO5 — the CC1101 async data line the RMT reads) for ~5 ms.
/// Returns true if the line changed level at least once (a real modulated signal),
/// false if it held steady. A steady line means a blocking RMT receive would wait
/// forever for an idle gap (the classic case: an OOK preset demodulating a
/// constant-amplitude FSK carrier). Reads the GPIO input register directly so it
/// never disturbs the RMT's ownership of the pin.
fn gdo0_has_edges(delay: &Delay) -> bool {
    const GPIO_IN_REG: *const u32 = 0x6000_403C as *const u32; // ESP32-S3 GPIO_IN (pins 0..31)
    const GDO0_MASK: u32 = 1 << 5; // GPIO5
    let first = unsafe { core::ptr::read_volatile(GPIO_IN_REG) } & GDO0_MASK;
    for _ in 0..250 {
        delay.delay_micros(20); // ~5 ms total
        let now = unsafe { core::ptr::read_volatile(GPIO_IN_REG) } & GDO0_MASK;
        if now != first {
            return true;
        }
    }
    false
}

/// Decode a whole accumulated transmission the way the proven round-trip does
/// (reset → feed every pulse → flush), then push any decodes as captures. Returns
/// true if a capture was added.
///
/// Unlike kat-core's `process_signal_stream`, this runs the feed loop here so it can
/// pet the watchdog as it goes: feeding ~N hundred pulses to all 155 decoders can
/// take a couple of seconds (crypto-capable decoders do real work), which would
/// otherwise trip the 4 s watchdog mid-decode and reboot ("rebooted capturing Kia").
fn decode_stream(
    app: &mut App,
    registry: &mut ProtocolRegistry,
    pulses: &[LevelDuration],
    hz: u32,
    preset_name: &str,
    wdt: &mut Rwdt,
) -> bool {
    // Only run decoders that can match the modulation we captured under — ~5x fewer
    // than all 155, so decode is fast, and no wrong-modulation garbage reaches a
    // decoder that might loop/over-allocate on it.
    registry.enable_for_preset(preset_name);
    registry.reset();
    wdt.feed();
    let mut got = false;
    for (i, p) in pulses.iter().enumerate() {
        got |= ingest(app, registry.feed(p.level, p.duration_us, hz));
        if i & 31 == 0 {
            wdt.feed(); // pet the watchdog every 32 pulses through the decode
        }
    }
    wdt.feed();
    got |= ingest(app, registry.flush());
    wdt.feed();
    got
}

/// Turn a burst's decodes into captures (deduped). Returns true if any were added.
fn ingest(app: &mut App, decs: Vec<Decode>) -> bool {
    let mut added = false;
    for (name, sig) in decs {
        // (no serial println per decode — a flood with no host reading would block
        // the JTAG-serial FIFO and freeze the device; captures show on screen.)
        // Tail-follow: if the user is viewing the newest row (not scrolled up to
        // inspect an older capture), keep the view pinned to new arrivals so a fresh
        // decode is actually visible instead of appended off the bottom of the list.
        let was_tailing = {
            let v = app.visible();
            v.is_empty() || app.sel + 1 >= v.len()
        };
        let id = app.next_id;
        let before = app.captures.len();
        app.push(Capture {
            id,
            name: name.clone(),
            serial: sig.serial,
            button: sig.button,
            counter: sig.counter,
            crc: sig.crc_valid,
            data: sig.data,
            bits: sig.data_count_bit,
            enc: sig.encoder_capable,
            extra: sig.extra,
            freq: app.freq,
            preset: app.rx_preset,
        });
        if app.captures.len() != before {
            app.next_id += 1;
            app.status = format!("Received {name}");
            app.status_err = false;
            added = true;
            if was_tailing {
                let n = app.visible().len();
                app.sel = n.saturating_sub(1);
                app.clamp(n);
            }
        }
    }
    added
}

/// Apply the radio preset + frequency for the current settings and enter RX.
fn arm(radio: &mut cc1101::Cc1101<impl embedded_hal::spi::SpiBus>, app: &App) {
    radio.write_preset(PRESETS[app.rx_preset].regs);
    radio.set_freq(FREQS[app.freq].0);
    radio.start_rx();
}

/// Transmit the selected capture: re-encode it with `kat-core` (like KAT's
/// Send/Unlock actions), then key the CC1101 in async-serial TX by driving GDO0
/// (GPIO5) with the pulse waveform, and return to RX. Rolling captures advance
/// their stored code so the next send is a fresh one.
///
/// Note: the RF output is unverified (no transmitter test gear in this session);
/// the register setup follows the Flipper/KAT async-TX convention.
fn do_transmit(
    app: &mut App,
    registry: &ProtocolRegistry,
    radio: &mut cc1101::Cc1101<impl embedded_hal::spi::SpiBus>,
    delay: &Delay,
) {
    let vis = app.visible();
    let idx = match vis.get(app.sel) {
        Some(&i) => i,
        None => return,
    };
    let cap = app.captures[idx].clone();
    let dec = match registry.get(&cap.name) {
        Some(d) => d,
        None => {
            app.status = format!("{}: no decoder", cap.name);
            app.status_err = true;
            return;
        }
    };
    if !dec.supports_encoding() {
        app.status = format!("{}: TX not supported", cap.name);
        app.status_err = true;
        return;
    }
    let sig = DecodedSignal {
        serial: cap.serial,
        button: cap.button,
        counter: cap.counter,
        crc_valid: cap.crc,
        data: cap.data,
        data_count_bit: cap.bits,
        encoder_capable: cap.enc,
        extra: cap.extra,
        protocol_display_name: None,
    };
    let use_next = app.tx_next;
    let btn = app.tx_button;
    let encoded = if use_next { dec.encode_next(&sig) } else { dec.encode(&sig, btn) };
    let wave = match encoded {
        Some(w) if !w.is_empty() => w,
        _ => {
            app.status = format!("{}: encode failed", cap.name);
            app.status_err = true;
            return;
        }
    };

    // Configure the radio for the capture's band/modulation, then key it.
    radio.write_preset(PRESETS[cap.preset].regs);
    radio.set_freq(FREQS[cap.freq].0);
    radio.enter_tx();
    {
        // Drive GDO0 (GPIO5) with the OOK/FSK keying waveform. GPIO5 is normally
        // the RMT RX input; we steal it as an output for the burst, then hand it
        // back as an input so the RMT keeps reading it (forget avoids a drop that
        // would reset the pad).
        let mut pin = Flex::new(unsafe { AnyPin::steal(5) });
        pin.apply_output_config(&OutputConfig::default());
        pin.set_input_enable(false);
        pin.set_output_enable(true);
        pin.set_low();
        for ld in &wave {
            pin.set_level(if ld.level { Level::High } else { Level::Low });
            delay.delay_micros(ld.duration_us);
        }
        pin.set_low();
        pin.set_output_enable(false);
        pin.set_input_enable(true);
        core::mem::forget(pin);
    }
    radio.start_rx();

    // Advance a rolling capture's stored code (so the next send differs).
    if let Some(sent) = dec.sent_signal(&sig, btn) {
        app.captures[idx].counter = sent.counter;
        app.captures[idx].data = sent.data;
        app.captures[idx].extra = sent.extra;
    }
    app.status = format!("Sent {} ({}p)", cap.name, wave.len());
    app.status_err = false;
}

/// Lighter re-arm for an auto-cycle modulation change: the frequency is unchanged,
/// so just load the new preset's modem config and re-enter RX (MCSM0 auto-calibrates
/// on IDLE→RX). Skips the explicit set_freq + SCAL that `arm` does — much faster to
/// cycle, so a held remote is tried across all modulations sooner.
fn arm_mod(radio: &mut cc1101::Cc1101<impl embedded_hal::spi::SpiBus>, app: &App) {
    radio.write_preset(PRESETS[app.rx_preset].regs);
    radio.start_rx();
}

/// Handle one key for the current screen. Returns true if a redraw is needed.
fn handle_key(
    app: &mut App,
    radio: &mut cc1101::Cc1101<impl embedded_hal::spi::SpiBus>,
    k: char,
) -> bool {
    match app.screen {
        ScreenId::List => match k {
            K_DOWN => {
                let n = app.visible().len();
                if n > 0 {
                    app.sel = (app.sel + 1).min(n - 1);
                    app.clamp(n);
                }
                true
            }
            K_UP => {
                let n = app.visible().len();
                app.sel = app.sel.saturating_sub(1);
                app.clamp(n);
                true
            }
            K_RX => {
                app.rx_on = !app.rx_on;
                if app.rx_on {
                    app.auto_i = 0;
                    app.switch_ctr = 0;
                    app.rx_preset = if app.auto { AUTO_SCAN[0] } else { app.preset };
                    arm(radio, app);
                    println!("RX ON freq={} preset={}", FREQS[app.freq].1, PRESETS[app.rx_preset].name);
                    app.status = if app.auto {
                        format!("Receiving {} auto AM/FM", FREQS[app.freq].1)
                    } else {
                        format!("Receiving {} {}", FREQS[app.freq].1, PRESETS[app.preset].name)
                    };
                } else {
                    app.status = "Stopped".to_string();
                }
                app.status_err = false;
                true
            }
            K_SORT => {
                app.sort = app.sort.next();
                let n = app.visible().len();
                app.clamp(n);
                true
            }
            K_FILTER => {
                app.screen = ScreenId::Filter;
                app.filter_buf = app.filter.clone().unwrap_or_default();
                true
            }
            K_SETTINGS => {
                app.screen = ScreenId::Settings;
                app.set_field = 0;
                true
            }
            K_SCAN => {
                app.screen = ScreenId::Scan;
                app.scan_rssi = [-200; FREQS.len()];
                app.scan_band = 0;
                app.scan_peak = 0;
                true
            }
            K_TXTEST => {
                // Diagnostic: key a known 433.92 OOK pattern continuously so a
                // HackRF/SDR can confirm the TX path really transmits.
                radio.write_preset(PRESETS[0].regs); // AM650 OOK
                radio.set_freq(FREQS[DEFAULT_FREQ].0); // 433.92
                radio.enter_tx();
                app.rx_on = false;
                app.screen = ScreenId::TxTest;
                app.status = "TX TEST 433.92 OOK".to_string();
                app.status_err = false;
                true
            }
            K_HELP => {
                app.screen = ScreenId::Help;
                true
            }
            K_ENTER if !app.captures.is_empty() => {
                app.screen = ScreenId::Action;
                app.menu_sel = 0;
                true
            }
            K_DETAILS if !app.captures.is_empty() => {
                app.screen = ScreenId::Details;
                true
            }
            K_ESC => {
                let changed = app.filter.is_some() || !app.status.is_empty();
                app.filter = None;
                app.status.clear();
                changed
            }
            _ => false,
        },

        ScreenId::Settings => match k {
            K_UP => {
                app.set_field = (app.set_field + 2) % 3;
                true
            }
            K_DOWN => {
                app.set_field = (app.set_field + 1) % 3;
                true
            }
            K_LEFT | K_RIGHT => {
                let fwd = k == K_RIGHT;
                match app.set_field {
                    0 => {
                        app.freq = step(app.freq, FREQS.len(), fwd);
                    }
                    1 => {
                        app.preset = step(app.preset, PRESETS.len(), fwd);
                        if !app.auto {
                            app.rx_preset = app.preset;
                        }
                    }
                    _ => {
                        app.auto = !app.auto;
                        app.auto_i = 0;
                        app.switch_ctr = 0;
                        app.rx_preset = if app.auto { AUTO_SCAN[0] } else { app.preset };
                    }
                }
                if app.rx_on {
                    arm(radio, app);
                }
                true
            }
            K_ESC | K_ENTER | K_SETTINGS => {
                app.screen = ScreenId::List;
                true
            }
            _ => false,
        },

        ScreenId::Action => match k {
            K_UP => {
                app.menu_sel = app.menu_sel.saturating_sub(1);
                true
            }
            K_DOWN => {
                app.menu_sel = (app.menu_sel + 1).min(3);
                true
            }
            K_ENTER => {
                match app.menu_sel {
                    0 => {
                        // Open the transmit submenu; populate the protocol's named
                        // buttons (Lock/Unlock/…) from kat-core's info table.
                        app.tx_btns.clear();
                        if let Some(&idx) = app.visible().get(app.sel) {
                            let name = app.captures[idx].name.clone();
                            if let Some(info) = kat_core::protocols::info::lookup(&name) {
                                for code in 0u8..=15 {
                                    if let Some(label) = info.button_name(&name, code) {
                                        // skip the generic catch-all + duplicate names
                                        if label.eq_ignore_ascii_case("other")
                                            || label.eq_ignore_ascii_case("unknown")
                                            || label.is_empty()
                                            || app.tx_btns.iter().any(|(_, l)| l == label)
                                        {
                                            continue;
                                        }
                                        app.tx_btns.push((code, label.to_string()));
                                    }
                                }
                            }
                        }
                        app.screen = ScreenId::TxMenu;
                        app.menu_sel = 0;
                    }
                    1 => app.screen = ScreenId::Details,
                    2 => {
                        // Delete the selected capture.
                        let vis = app.visible();
                        if let Some(&idx) = vis.get(app.sel) {
                            app.captures.remove(idx);
                            app.status = "Deleted".to_string();
                            app.status_err = false;
                        }
                        let n = app.visible().len();
                        app.clamp(n);
                        app.screen = ScreenId::List;
                    }
                    _ => app.screen = ScreenId::List,
                }
                true
            }
            K_ESC => {
                app.screen = ScreenId::List;
                true
            }
            _ => false,
        },

        ScreenId::Details | ScreenId::Help => match k {
            K_ESC | K_ENTER | K_DETAILS => {
                app.screen = ScreenId::List;
                true
            }
            _ => false,
        },

        ScreenId::Scan => match k {
            K_ESC | K_ENTER | K_SCAN => {
                app.screen = ScreenId::List;
                // the sweep retuned the radio; restore the selected band if receiving
                if app.rx_on {
                    arm(radio, app);
                }
                true
            }
            _ => false,
        },

        ScreenId::TxMenu => {
            // Layout: [named buttons…], then Next-code, Button-0xN cycle, Back.
            let n = app.tx_btns.len();
            let i_next = n;
            let i_cycle = n + 1;
            let i_back = n + 2;
            match k {
                K_UP => {
                    app.menu_sel = app.menu_sel.saturating_sub(1);
                    true
                }
                K_DOWN => {
                    app.menu_sel = (app.menu_sel + 1).min(i_back);
                    true
                }
                K_LEFT | K_RIGHT if app.menu_sel == i_cycle => {
                    let fwd = k == K_RIGHT;
                    app.tx_button = match (app.tx_button, fwd) {
                        (1, true) => 2,
                        (2, true) => 4,
                        (4, true) => 8,
                        (8, true) => 1,
                        (_, true) => 1,
                        (1, false) => 8,
                        (2, false) => 1,
                        (4, false) => 2,
                        (8, false) => 4,
                        (_, false) => 1,
                    };
                    true
                }
                K_ENTER => {
                    let sel = app.menu_sel;
                    if sel < n {
                        app.tx_button = app.tx_btns[sel].0;
                        app.tx_next = false;
                        app.pending_tx = true;
                        app.screen = ScreenId::List;
                    } else if sel == i_next {
                        app.tx_next = true;
                        app.pending_tx = true;
                        app.screen = ScreenId::List;
                    } else if sel == i_cycle {
                        app.tx_next = false;
                        app.pending_tx = true;
                        app.screen = ScreenId::List;
                    } else {
                        app.screen = ScreenId::Action;
                    }
                    true
                }
                K_ESC => {
                    app.screen = ScreenId::Action;
                    true
                }
                _ => false,
            }
        }

        ScreenId::TxTest => match k {
            K_ESC | K_ENTER | K_TXTEST => {
                // Stop transmitting; resume receive.
                app.rx_on = true;
                app.rx_preset = if app.auto { AUTO_SCAN[0] } else { app.preset };
                arm(radio, app);
                app.status = "TX test stopped".to_string();
                app.screen = ScreenId::List;
                true
            }
            _ => false,
        },

        ScreenId::Filter => match k {
            K_ENTER => {
                app.filter = if app.filter_buf.is_empty() { None } else { Some(app.filter_buf.clone()) };
                app.sel = 0;
                app.scroll = 0;
                app.screen = ScreenId::List;
                true
            }
            K_ESC => {
                app.screen = ScreenId::List;
                true
            }
            K_BKSP => {
                app.filter_buf.pop();
                true
            }
            c if (' '..='~').contains(&c) => {
                app.filter_buf.push(c);
                true
            }
            _ => false,
        },
    }
}

fn render(screen: &mut Screen, app: &App, _version: u8) {
    match app.screen {
        ScreenId::Settings => {
            let items = [
                format!("Freq : {} MHz", FREQS[app.freq].1),
                format!("Mod  : {}{}", PRESETS[app.preset].name, if app.auto { " (auto override)" } else { "" }),
                format!("Auto AM/FM : {}", if app.auto { "ON" } else { "off" }),
            ];
            let refs = [items[0].as_str(), items[1].as_str(), items[2].as_str()];
            screen.overlay_menu("Radio Settings", &refs, app.set_field, "j/k field  h/l change  ` back");
        }
        ScreenId::Action => {
            screen.overlay_menu(
                "Capture Actions",
                &["Transmit (re-send)", "View details", "Delete capture", "Back"],
                app.menu_sel,
                "j/k  Enter select  ` back",
            );
        }
        ScreenId::Help => {
            screen.overlay_text(
                "Keys",
                &[
                    "j / k    move selection",
                    "r        start / stop receive",
                    "f        frequency scan (RSSI)",
                    "Enter    actions (TX/details)",
                    "a        full details",
                    "/        filter list",
                    "s        cycle sort",
                    "Tab      radio settings",
                    "`        close / clear (Esc)",
                ],
                "` close",
            );
        }
        ScreenId::Scan => {
            let labels: Vec<&str> = FREQS.iter().map(|(_, l)| *l).collect();
            screen.scan_view(&labels, &app.scan_rssi, app.scan_peak);
        }
        ScreenId::TxMenu => {
            let mut items: Vec<String> = app
                .tx_btns
                .iter()
                .map(|(c, label)| format!("{label} (0x{c:X})"))
                .collect();
            items.push("Send next code (rolling)".to_string());
            items.push(format!("Send button 0x{:X}", app.tx_button));
            items.push("Back".to_string());
            let refs: Vec<&str> = items.iter().map(|s| s.as_str()).collect();
            screen.overlay_menu("Transmit", &refs, app.menu_sel, "j/k  h/l btn  Enter");
        }
        ScreenId::TxTest => {
            screen.overlay_text(
                "TX TEST",
                &[
                    "Transmitting now:",
                    "  433.92 MHz",
                    "  OOK ~833 Hz square",
                    "",
                    "Capture with HackRF.",
                ],
                "` stop",
            );
        }
        ScreenId::Details => {
            let vis = app.visible();
            if let Some(&idx) = vis.get(app.sel) {
                let c = &app.captures[idx];
                let l: [String; 10] = [
                    format!("Protocol : {}", c.name),
                    format!("Frequency: {} MHz", FREQS[c.freq].1),
                    format!("Modulation: {}", pname(c.preset)),
                    match c.serial {
                        Some(s) => format!("Serial   : 0x{s:X}"),
                        None => "Serial   : \u{2014}".to_string(),
                    },
                    match c.button {
                        Some(b) => format!("Button   : 0x{b:X}"),
                        None => "Button   : \u{2014}".to_string(),
                    },
                    match c.counter {
                        Some(n) => format!("Counter  : {n}"),
                        None => "Counter  : \u{2014}".to_string(),
                    },
                    format!("CRC      : {}", if c.crc { "OK" } else { "none/FAIL" }),
                    format!("Encoder  : {}", if c.enc { "yes" } else { "no" }),
                    format!("Bits     : {}", c.bits),
                    format!("Data 0x{:0w$X}", c.data, w = ((c.bits + 3) / 4).min(16)),
                ];
                let refs: Vec<&str> = l.iter().map(|s| s.as_str()).collect();
                screen.overlay_text(&format!("#{:02} Details", c.id), &refs, "` close");
            } else {
                screen.overlay_text("Details", &["(no capture)"], "` close");
            }
        }
        ScreenId::List | ScreenId::Filter => {
            let vis = app.visible();
            // rows
            let mut rowdata: Vec<(u32, bool, String, String)> = Vec::new();
            for &i in &vis {
                let c = &app.captures[i];
                let info = match c.serial {
                    Some(s) => format!("sn:{s:X}"),
                    None => format!("{}b", c.bits),
                };
                rowdata.push((c.id, false, c.name.clone(), info));
            }
            let rows: Vec<Row> = rowdata
                .iter()
                .map(|(id, star, name, info)| Row { id: *id, name, info, star: *star })
                .collect();

            // detail (2 lines) for the selected capture
            let (d0, d1) = match vis.get(app.sel) {
                Some(&idx) => detail_lines(&app.captures[idx]),
                None => (String::new(), String::new()),
            };

            // filter editing shows in the status line with a cursor
            let (status, status_err, hint): (String, bool, &str) = if app.screen == ScreenId::Filter
            {
                (format!("/{}\u{2588}", app.filter_buf), false, "Enter apply  ` cancel")
            } else if app.status.is_empty() {
                (String::new(), false, "j/k move  r rx  f scan  Enter act  ? help")
            } else {
                (app.status.clone(), app.status_err, "j/k \u{b7} r rx \u{b7} / find \u{b7} ? help")
            };

            let dref: [&str; 2] = [d0.as_str(), d1.as_str()];
            let fref = app.filter.as_deref();
            // Title preset: the live cycling preset while receiving (with an "A"
            // marker in Auto AM/FM), else the manual setting ("auto" when armed so).
            let preset_label = if app.rx_on {
                if app.auto { format!("A:{}", PRESETS[app.rx_preset].name) } else { PRESETS[app.rx_preset].name.to_string() }
            } else if app.auto {
                "auto".to_string()
            } else {
                PRESETS[app.preset].name.to_string()
            };
            let view = MainView {
                freq: FREQS[app.freq].1,
                preset: &preset_label,
                rx_on: app.rx_on,
                rows: &rows,
                sel: app.sel,
                scroll: app.scroll,
                shown: vis.len(),
                total: app.captures.len(),
                sort: app.sort.label(),
                filter: fref,
                detail: &dref,
                status: &status,
                status_err,
                hint,
            };
            screen.main_view(&view);
        }
    }
}

fn pname(i: usize) -> &'static str {
    PRESETS[i % PRESETS.len()].name
}

/// Cycle an index in `0..len` forward or backward, wrapping.
fn step(i: usize, len: usize, fwd: bool) -> usize {
    if fwd {
        (i + 1) % len
    } else {
        (i + len - 1) % len
    }
}

/// The two detail-panel lines for a capture (KAT's detail fields, condensed).
fn detail_lines(c: &Capture) -> (String, String) {
    let mut l0 = String::new();
    match c.serial {
        Some(s) => l0.push_str(&format!("Ser {s:X}")),
        None => l0.push_str("Ser \u{2014}"),
    }
    if let Some(b) = c.button {
        l0.push_str(&format!("  Btn {b:X}"));
    }
    if let Some(n) = c.counter {
        l0.push_str(&format!("  Cnt {n}"));
    }
    let crc = if c.crc { "CRC OK" } else { "CRC --" };
    let l1 = format!("{} {} {} {}b", FREQS[c.freq].1, pname(c.preset), crc, c.bits);
    (l0, l1)
}
