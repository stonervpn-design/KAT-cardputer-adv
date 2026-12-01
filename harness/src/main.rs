//! Host harness: for selected protocols, build a DecodedSignal, encode it with
//! kat-core (the exact waveform the on-device decoder expects), then synthesize
//! HackRF IQ (.cs8) using the protocol's own modulation/deviation from the info
//! table. TX these at 433.92 → the Cardputer should decode them back.

use std::f32::consts::PI;
use std::fs::{self, File};
use std::io::Write;

use kat_core::protocols::{DecodedSignal, ProtocolRegistry};
use kat_core::radio::preset::TxModulation;
use kat_core::radio::LevelDuration;

const SR: f32 = 2_000_000.0; // HackRF sample rate
const AMP: f32 = 110.0;
const OOK_OFFSET_HZ: f32 = 0.0; // on-tune OOK carrier (CC1101 ASK demod expects it at freq)
const REPS: usize = 12; // repeat the frame so the Cardputer's auto-cycle lands on it
const GAP_US: u32 = 25_000;

fn push_iq(out: &mut Vec<i8>, i: f32, q: f32) {
    out.push(i.clamp(-127.0, 127.0) as i8);
    out.push(q.clamp(-127.0, 127.0) as i8);
}

/// Synthesize IQ for a level/duration waveform under the given modulation.
fn synth(wave: &[LevelDuration], modu: TxModulation) -> Vec<i8> {
    let mut out = Vec::new();
    let mut phase = 0f32;
    let gap = LevelDuration::new(false, GAP_US);
    for _ in 0..REPS {
        for ld in wave.iter().chain(std::iter::once(&gap)) {
            let n = ((ld.duration_us as f32) * SR / 1.0e6) as usize;
            for _ in 0..n {
                match modu {
                    TxModulation::Ook => {
                        // carrier (offset from DC) while high, silent while low
                        if ld.level {
                            push_iq(&mut out, AMP * phase.cos(), AMP * phase.sin());
                        } else {
                            push_iq(&mut out, 0.0, 0.0);
                        }
                        phase += 2.0 * PI * OOK_OFFSET_HZ / SR;
                    }
                    TxModulation::Fsk { deviation_hz } => {
                        // continuous carrier; frequency shifts with the bit level
                        let f = if ld.level { deviation_hz as f32 } else { -(deviation_hz as f32) };
                        push_iq(&mut out, AMP * phase.cos(), AMP * phase.sin());
                        phase += 2.0 * PI * f / SR;
                    }
                }
                if phase > 2.0 * PI {
                    phase -= 2.0 * PI;
                }
            }
        }
    }
    out
}

fn main() {
    let reg = ProtocolRegistry::new();
    let out_dir = "/mnt/c/Users/stone/kat-cardputer-adv/harness/out";
    let _ = fs::create_dir_all(out_dir);

    // (name, bits, serial, button, counter, data) — generic but plausible inputs.
    // Fixed-code OOK protocols decode back to `data`; rolling ones use serial/cnt.
    let targets: &[(&str, usize, u32, u8, u16, u64)] = &[
        ("Princeton", 24, 0, 0, 0, 0x0A_BC12),
        ("CAME", 12, 0, 0, 0, 0x0E5),
        ("CAME TWEE", 54, 0, 0, 0, 0x0003_FF72_E0E0),
        ("Holtek", 40, 0, 0, 0, 0x00_1234_5678),
        ("Holtek HT12X", 12, 0, 0, 0, 0x0AB),
        ("Nice FLO", 12, 0, 0, 0, 0x123),
        ("Ansonic", 12, 0, 0, 0, 0x0CA),
        ("Chamberlain Code", 10, 0, 0, 0, 0x155),
        ("Linear", 10, 0, 0, 0, 0x2AA),
        ("KeeLoq", 66, 0x1A2B3C, 2, 0x10, 0),
        ("Kia V0", 0, 0x0B11_554C, 1, 12693, 0),
    ];

    for &(name, bits, serial, button, counter, data) in targets {
        let dec = match reg.get(name) {
            Some(d) => d,
            None => {
                println!("SKIP {name}: not registered");
                continue;
            }
        };
        if !dec.supports_encoding() {
            println!("SKIP {name}: no encoder");
            continue;
        }
        let mut sig = DecodedSignal::new(data, bits);
        if serial != 0 {
            sig.serial = Some(serial);
        }
        if button != 0 {
            sig.button = Some(button);
        }
        if counter != 0 {
            sig.counter = Some(counter);
        }
        sig.crc_valid = true;
        sig.encoder_capable = true;

        let wave = dec
            .encode(&sig, if button != 0 { button } else { 1 })
            .or_else(|| dec.encode(&sig, 0))
            .or_else(|| dec.encode_next(&sig));
        let wave = match wave {
            Some(w) if !w.is_empty() => w,
            _ => {
                println!("FAIL {name}: encode returned nothing");
                continue;
            }
        };

        // Modulation from the protocol's own preset table (else OOK).
        let modu = kat_core::protocols::info::lookup(name)
            .and_then(|i| i.presets.first().map(|p| p.modulation()))
            .unwrap_or(TxModulation::Ook);

        // --- Pure-software round-trip: feed the encoded waveform back into a
        // fresh registry (same code as on-device, incl. the flush path) and check
        // this protocol decodes. No RF — isolates the decoder logic. ---
        let mut rt = ProtocolRegistry::new();
        let decs = rt.process_signal_stream(&wave, 433_920_000);
        let matched = decs.iter().any(|(n, _)| n == name || n.starts_with(name));
        let names: Vec<&str> = decs.iter().map(|(n, _)| n.as_str()).collect();
        let verdict = if matched { "ROUND-TRIP OK " } else { "ROUND-TRIP MISS" };

        let iq = synth(&wave, modu);
        let fname = format!("{out_dir}/{}.cs8", name.replace(' ', "_"));
        let mut f = File::create(&fname).unwrap();
        f.write_all(bytemuck_cast(&iq)).unwrap();
        println!(
            "{verdict} {name}: {} pulses, {:?}; decoded as {:?}",
            wave.len(),
            modu,
            names
        );
    }
}

fn bytemuck_cast(v: &[i8]) -> &[u8] {
    // i8 and u8 have identical layout; reinterpret for file write.
    unsafe { core::slice::from_raw_parts(v.as_ptr() as *const u8, v.len()) }
}
