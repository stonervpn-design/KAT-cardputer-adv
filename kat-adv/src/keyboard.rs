//! Cardputer-ADV keyboard: a TCA8418 matrix controller on I2C0 (SDA GPIO8,
//! SCL GPIO9, addr 0x34). Blocking FIFO poll — no interrupt/async — returning
//! the plain character of each key press. Matrix config and layout are from the
//! `cardputer-adv` BSP (the 0x7F/0xFF/0x00 KP_GPIO "ghost-key" fix).
//!
//! App navigation keys: `;`=up `.`=down `,`=left `/`=right, Enter=select,
//! `` ` ``=back/escape.

use esp_hal::{
    i2c::master::{Config as I2cConfig, I2c},
    peripherals::{GPIO8, GPIO9, I2C0},
    time::Rate,
    Blocking,
};

const ADDRESS: u8 = 0x34;
const CFG: u8 = 0x01;
const INT_STAT: u8 = 0x02;
const KEY_LCK_EC: u8 = 0x03;
const KEY_EVENT_A: u8 = 0x04;
const KP_GPIO1: u8 = 0x1D;
const KE_IEN: u8 = 0x01;
const ALL_INTERRUPTS: u8 = 0x1F;
/// KP_GPIO1–3: rows 0–6, columns 0–7, none in 8–9.
const MATRIX: [u8; 3] = [0x7F, 0xFF, 0x00];

/// Plain characters per layout row (4 rows × 14). '\n' Enter, '\x08' Backspace,
/// '\t' Tab, '\0' a modifier (ignored).
#[rustfmt::skip]
const LAYOUT: [[char; 14]; 4] = [
    ['`','1','2','3','4','5','6','7','8','9','0','-','=','\u{8}'],
    ['\t','q','w','e','r','t','y','u','i','o','p','[',']','\\'],
    ['\0','\0','a','s','d','f','g','h','j','k','l',';','\'','\n'],
    ['\0','\0','\0','z','x','c','v','b','n','m',',','.','/',' '],
];

/// The plain char for a TCA8418 key number (1–80), via the BSP's matrix wiring.
fn key_char(number: u8) -> Option<char> {
    let index = number.checked_sub(1).filter(|&i| i < 80)?;
    let (row, col) = ((index / 10) as usize, (index % 10) as usize);
    if col >= 8 {
        return None;
    }
    let c = *LAYOUT.get(col % 4)?.get(row * 2 + usize::from(col >= 4))?;
    (c != '\0').then_some(c)
}

pub struct Keyboard {
    i2c: I2c<'static, Blocking>,
}

impl Keyboard {
    pub fn new(i2c0: I2C0<'static>, sda: GPIO8<'static>, scl: GPIO9<'static>) -> Self {
        let i2c = I2c::new(i2c0, I2cConfig::default().with_frequency(Rate::from_khz(400)))
            .unwrap()
            .with_sda(sda)
            .with_scl(scl);
        let mut kb = Self { i2c };
        kb.init();
        kb
    }

    fn w(&mut self, reg: u8, val: u8) {
        let _ = self.i2c.write(ADDRESS, &[reg, val]);
    }
    fn r(&mut self, reg: u8) -> u8 {
        let mut b = [0u8];
        let _ = self.i2c.write_read(ADDRESS, &[reg], &mut b);
        b[0]
    }

    fn init(&mut self) {
        for (i, &m) in MATRIX.iter().enumerate() {
            self.w(KP_GPIO1 + i as u8, m);
        }
        // drain any stale events
        for _ in 0..10 {
            if self.r(KEY_EVENT_A) == 0 {
                break;
            }
        }
        self.w(INT_STAT, ALL_INTERRUPTS);
        let cfg = self.r(CFG);
        self.w(CFG, cfg | KE_IEN);
        self.w(INT_STAT, ALL_INTERRUPTS);
    }

    /// Diagnostic: read any register.
    pub fn reg_peek(&mut self, r: u8) -> u8 {
        self.r(r)
    }

    /// Diagnostic: one raw FIFO byte (0 = empty); bit7=press, bits6-0=key number.
    pub fn raw_event(&mut self) -> u8 {
        let ev = self.r(KEY_EVENT_A);
        self.w(INT_STAT, ALL_INTERRUPTS);
        ev
    }

    /// Poll the FIFO; return the first key *press* char this call sees (releases
    /// and modifiers ignored). None if nothing pressed. Non-blocking.
    pub fn poll(&mut self) -> Option<char> {
        let count = (self.r(KEY_LCK_EC) & 0x0F) as usize;
        let mut pressed = None;
        for _ in 0..count.max(1) {
            let ev = self.r(KEY_EVENT_A);
            if ev == 0 {
                break;
            }
            // bit7 = press; bits6-0 = key number
            if ev & 0x80 != 0 {
                if let Some(c) = key_char(ev & 0x7F) {
                    if pressed.is_none() {
                        pressed = Some(c);
                    }
                }
            }
        }
        self.w(INT_STAT, ALL_INTERRUPTS);
        pressed
    }
}
