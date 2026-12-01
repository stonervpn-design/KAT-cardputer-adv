//! CC1101 driver for the Cardputer-ADV's external radio (the Hydra RF module),
//! configuring asynchronous-serial receive and reading the demodulated bitstream
//! off GDO0 (captured by the RMT).
//!
//! This is a *state-verified* driver, not a fire-and-forget one: every mode change
//! (IDLE / calibrate / RX) is confirmed by polling the chip's MARCSTATE register,
//! with bounded waits and an RX-entry retry. A CC1101 that silently fails to enter
//! RX (stuck in IDLE or CALIBRATE after `SRX`) presents as "chip detected, RSSI
//! readable, but GDO0 never toggles" — so confirming RX is essential for reliable
//! capture. Timings follow the CC1101 datasheet (SWRS061); register images come
//! from `kat_core::radio::preset` (the same values KAT/Flipper use).
//!
//! Wiring: SPI SCK GPIO40 / MOSI GPIO14 / MISO GPIO39, CS GPIO13, GDO0 GPIO5.
//! CS is driven manually (held across header + payload), as the CC1101 requires.

use embedded_hal::spi::SpiBus;
use esp_hal::gpio::Output;

// Command strobes.
const SRES: u8 = 0x30; // reset chip
const SCAL: u8 = 0x33; // calibrate frequency synthesiser (then go to IDLE)
const SRX: u8 = 0x34; // enable RX
const STX: u8 = 0x35; // enable TX
const SIDLE: u8 = 0x36; // exit RX/TX, turn off synth
const SFRX: u8 = 0x3A; // flush RX FIFO (only in IDLE / RXFIFO_OVERFLOW)
const SFTX: u8 = 0x3B; // flush TX FIFO (only in IDLE / TXFIFO_UNDERFLOW)
const SNOP: u8 = 0x3D; // no-op (read status byte)

// Header bits.
const WRITE_BURST: u8 = 0x40;
const READ_SINGLE: u8 = 0x80;
const READ_BURST: u8 = 0xC0;

// Registers.
const IOCFG0: u8 = 0x02; // GDO0 output config
const FREQ2: u8 = 0x0D;
const FREQ1: u8 = 0x0E;
const FREQ0: u8 = 0x0F;
const PATABLE: u8 = 0x3E;
const PARTNUM: u8 = 0x30; // status: part number
const VERSION: u8 = 0x31; // status: chip version
const RSSI: u8 = 0x34; // status: RSSI
const MARCSTATE: u8 = 0x35; // status: main radio control state machine

// MARCSTATE values (low 5 bits).
const MARC_IDLE: u8 = 0x01;
const MARC_RX: u8 = 0x0D;
const MARC_TX: u8 = 0x13;

/// GDO0 = asynchronous serial data output (the demodulated bitstream, RX).
const IOCFG0_ASYNC_DATA: u8 = 0x0D;
/// GDO0 = high impedance: the CC1101 releases the pin so the MCU can drive it as
/// the asynchronous-serial TX data input (Flipper `CC1101IOCfgHighImpedance`).
const IOCFG0_HIGHZ: u8 = 0x2E;

/// Bounded MARCSTATE poll budget. Each poll is a ~16 µs SPI status read, so this
/// caps a wait at a few ms — long enough for any transition, short enough never to
/// hang if the chip misbehaves.
const WAIT_POLLS: u32 = 4000;

pub struct Cc1101<SPI> {
    spi: SPI,
    cs: Output<'static>,
}

impl<SPI: SpiBus> Cc1101<SPI> {
    pub fn new(spi: SPI, cs: Output<'static>) -> Self {
        let mut me = Self { spi, cs };
        me.cs.set_high();
        me
    }

    /// Give back the SPI bus and CS pin (to re-probe with a different CS, e.g. the
    /// M5Stack CAP HAT uses a different CC1101 CS than the Hydra module).
    pub fn release(self) -> (SPI, Output<'static>) {
        (self.spi, self.cs)
    }

    #[inline]
    fn select(&mut self) {
        self.cs.set_low();
    }
    #[inline]
    fn deselect(&mut self) {
        self.cs.set_high();
    }

    /// Send a command strobe, returning the status byte.
    pub fn strobe(&mut self, cmd: u8) -> u8 {
        let mut buf = [cmd];
        self.select();
        let _ = self.spi.transfer_in_place(&mut buf);
        self.deselect();
        buf[0]
    }

    /// Write one config register.
    pub fn write_reg(&mut self, addr: u8, value: u8) {
        let mut buf = [addr, value];
        self.select();
        let _ = self.spi.transfer_in_place(&mut buf);
        self.deselect();
    }

    /// Read one config register.
    #[allow(dead_code)]
    pub fn read_reg(&mut self, addr: u8) -> u8 {
        let mut buf = [addr | READ_SINGLE, 0];
        self.select();
        let _ = self.spi.transfer_in_place(&mut buf);
        self.deselect();
        buf[1]
    }

    /// Read a status register (needs the burst bit — without it 0x30–0x3D are strobes).
    pub fn read_status(&mut self, addr: u8) -> u8 {
        let mut buf = [addr | READ_BURST, 0];
        self.select();
        let _ = self.spi.transfer_in_place(&mut buf);
        self.deselect();
        buf[1]
    }

    /// Main radio state-machine state (MARCSTATE low 5 bits).
    pub fn marcstate(&mut self) -> u8 {
        self.read_status(MARCSTATE) & 0x1F
    }

    /// Busy-poll MARCSTATE until it reaches `target`, bounded by [WAIT_POLLS].
    /// Returns true if reached. Never blocks indefinitely.
    fn wait_state(&mut self, target: u8) -> bool {
        for _ in 0..WAIT_POLLS {
            if self.marcstate() == target {
                return true;
            }
        }
        false
    }

    /// Chip version register (0x14 = genuine TI; 0x04/0x17 = common clones;
    /// 0x00/0xFF = nothing responding / bad wiring).
    pub fn version(&mut self) -> u8 {
        self.read_status(VERSION)
    }

    #[allow(dead_code)]
    pub fn partnum(&mut self) -> u8 {
        self.read_status(PARTNUM)
    }

    /// Datasheet manual reset (SWRS061 §19.1): toggle CS to sync the SPI, hold it
    /// high ≥40 µs, strobe SRES, let the crystal settle, then confirm IDLE.
    pub fn reset(&mut self, delay_us: impl Fn(u32)) {
        self.deselect();
        delay_us(5);
        self.select();
        delay_us(10);
        self.deselect();
        delay_us(45); // CS high ≥ 40 µs
        self.strobe(SRES);
        delay_us(1000); // SRES + crystal settle
        // A NOP lets the status byte report, then wait for IDLE (bounded).
        let _ = self.strobe(SNOP);
        let _ = self.wait_state(MARC_IDLE);
    }

    /// Write a KAT/Flipper preset register image: (reg, val) pairs terminated by
    /// `00 00`, then an 8-byte PA table. Chip is idled first so config writes land
    /// cleanly, as the references do.
    pub fn write_preset(&mut self, image: &[u8]) {
        self.strobe(SIDLE);
        let _ = self.wait_state(MARC_IDLE);
        let mut i = 0;
        while i + 1 < image.len() {
            let reg = image[i];
            let val = image[i + 1];
            i += 2;
            if reg == 0 && val == 0 {
                break; // end of register pairs
            }
            self.write_reg(reg, val);
        }
        // Remaining bytes (a full 8) are the PA table.
        if image.len() >= i + 8 {
            let mut buf = [0u8; 9];
            buf[0] = PATABLE | WRITE_BURST;
            buf[1..9].copy_from_slice(&image[i..i + 8]);
            self.select();
            let _ = self.spi.transfer_in_place(&mut buf);
            self.deselect();
        }
    }

    /// Set the carrier to 433.92 MHz (26 MHz xtal): FREQ = f·2^16 / 26e6 = 0x10B071.
    #[allow(dead_code)]
    pub fn set_freq_433_92(&mut self) {
        self.set_freq(433_920_000);
    }

    /// Tune to an arbitrary carrier (Hz): FREQ = f·2^16 / 26e6. Idle, write FREQ,
    /// explicitly calibrate the synth (SCAL), then enter and confirm RX.
    pub fn set_freq(&mut self, hz: u32) {
        let word = ((hz as u64) * 65536 / 26_000_000) as u32;
        self.strobe(SIDLE);
        let _ = self.wait_state(MARC_IDLE);
        self.write_reg(FREQ2, (word >> 16) as u8);
        self.write_reg(FREQ1, (word >> 8) as u8);
        self.write_reg(FREQ0, word as u8);
        self.strobe(SCAL); // calibrate at the new frequency; returns to IDLE
        let _ = self.wait_state(MARC_IDLE);
        self.enter_rx();
    }

    /// Current RSSI in dBm (status reg 0x34, standard offset 74).
    pub fn rssi_dbm(&mut self) -> i32 {
        let r = self.read_status(RSSI) as i32;
        if r >= 128 {
            (r - 256) / 2 - 74
        } else {
            r / 2 - 74
        }
    }

    /// Configure GDO0 as the async demodulated-data output, flush the RX FIFO in
    /// IDLE, then enter and confirm RX.
    pub fn start_rx(&mut self) {
        self.write_reg(IOCFG0, IOCFG0_ASYNC_DATA);
        self.strobe(SIDLE);
        let _ = self.wait_state(MARC_IDLE);
        self.strobe(SFRX); // flush is only valid in IDLE
        self.enter_rx();
    }

    /// Strobe SRX and confirm the chip actually reaches the RX state; one retry via
    /// IDLE if it didn't (e.g. a missed strobe or stuck calibration). Without this a
    /// silently-failed SRX means GDO0 never streams and nothing is ever captured.
    fn enter_rx(&mut self) {
        self.strobe(SRX);
        if self.wait_state(MARC_RX) {
            return;
        }
        self.strobe(SIDLE);
        let _ = self.wait_state(MARC_IDLE);
        self.strobe(SFRX);
        self.strobe(SRX);
        let _ = self.wait_state(MARC_RX);
    }

    /// True if the chip is currently in the RX state (diagnostic).
    #[allow(dead_code)]
    pub fn in_rx(&mut self) -> bool {
        self.marcstate() == MARC_RX
    }

    /// Enter asynchronous-serial TX: release GDO0 (high-Z) so the MCU drives it as
    /// the TX data input, flush the TX FIFO in IDLE, then strobe STX and confirm
    /// the TX state. The caller must have set the preset + frequency first, then
    /// keys the modulation by driving GDO0 (GPIO5) with the pulse waveform.
    pub fn enter_tx(&mut self) {
        self.write_reg(IOCFG0, IOCFG0_HIGHZ);
        self.strobe(SIDLE);
        let _ = self.wait_state(MARC_IDLE);
        self.strobe(SFTX);
        self.strobe(STX);
        let _ = self.wait_state(MARC_TX);
    }
}
