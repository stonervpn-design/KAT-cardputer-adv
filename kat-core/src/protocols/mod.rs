//! Protocol decoders/encoders and a lean registry.
//!
//! The `ProtocolDecoder` trait and `DecodedSignal`/`ProtocolTiming`/`FlipperKey`
//! types are KAT's, unchanged. The registry here keeps KAT's basic receive
//! semantics — feed every pulse to every decoder on the capture's frequency,
//! report whoever returns a frame — without KAT's host-only RF-gating, inverted-
//! polarity and dedup passes, which layer on later.

use crate::prelude::*;
use crate::radio::LevelDuration;

mod common;
pub use common::DecodedSignal;
pub mod flipper_key;
pub use flipper_key::FlipperKey;
pub mod info;
mod gate_buttons;
mod compustar_1wg3r;
mod continental_kr5v2x;

mod g1_common;

mod allstar_firefly;
mod alutech_at_4n;
mod ansonic;
mod audi;
mod audi_v1;
mod audi_v2;
mod audi_v3;
mod aut64;
mod beninca_arc;
mod bett;
mod bmw;
mod bmw_cas3;
mod bmw_v2;
mod bmw_v3;
mod burst;
mod came;
mod came_atomo;
mod came_twee;
mod cardin_s508;
mod chamberlain_code;
mod chevrolet_v0;
mod chrysler_v0;
mod clemsa;
mod datsun_lada;
mod dickert_mahs;
mod ditec_gol4;
mod doitrand;
mod doorbell32;
mod dooya;
mod ducato_v0;
mod elplast;
mod f_common;
mod faac_slh;
mod faac_tm;
mod feron;
mod fiat_marelli;
mod fiat_multi;
mod fiat_v0;
mod fiat_v1;
mod fiat_v2;
mod ford_v0;
mod ford_v1;
mod ford_v2;
mod ford_v3;
mod foxfw_common;
mod freezer;
mod g2_common;
mod g3_common;
mod g4_common;
mod g5_common;
mod g6_common;
mod gangqi;
mod gate_tx;
mod gm;
mod gm_rfa;
mod hay21;
mod hitag2;
mod hitag2_keys;
mod hitag2_rke;
mod hollarm;
mod holtek;
mod holtek_ht12x;
mod honda_static;
mod honda_v1;
mod honda_v10;
mod honda_v2;
mod honda_v2_v3;
mod honda_v4;
mod honda_v5;
mod honda_v6;
mod honda_v6_foxfw;
mod honda_v7;
mod honda_v8;
mod honda_v9;
mod honeywell;
mod honeywell_wdb;
mod hormann;
mod hormann_bisecur;
mod hyundai;
mod hyundai_kia_rio;
mod ido;
mod intertechno_v3;
mod isuzu_rolling;
mod isuzu_static;
mod jarolift;
mod jlr;
mod keeloq;
mod keeloq_barriers;
mod keeloq_common;
mod keeloq_generic;
mod keyfinder;
mod keyfinder2;
mod keys;
mod kia_denso;
mod kia_forte;
mod kia_mobis;
mod kia_v0;
mod kia_v1;
mod kia_v2;
mod kia_v3_v4;
mod kia_v5;
mod kia_v6;
mod kia_v7;
mod kinggates_stylo_4k;
mod land_rover_rke;
mod ldv_v0;
mod legrand;
mod lexus_ux;
mod lexus_v0;
mod linear;
mod linear_delta3;
mod magellan;
mod marantec;
mod marantec24;
mod mastercode;
mod mazda_infinity;
mod mazda_siemens;
mod mazda_v0;
mod mazda_v1;
mod mazda_v2;
mod megacode;
mod mercedes_v0;
mod mercedes_v1;
mod mitsubishi_v0;
mod mitsubishi_v1;
mod nero_radio;
mod nero_sketch;
mod nice_flo;
mod nice_flor_s;
mod nidec_rke;
mod nissan_v0;
mod nord_ice;
mod opel_rolling;
mod opel_v0;
mod opel_v1;
mod phoenix_v2;
mod porsche_cayenne;
mod power_smart;
mod prastel;
mod princeton;
mod proteco;
mod psa;
mod psa_two_button;
mod renault_one_button;
mod renault_v0;
mod renault_v1;
mod renault_v1_arf;
mod renault_v2;
mod renault_v3;
mod renault_v4;
mod revers_rb2;
mod roger;
mod santa_fe;
mod scher_khan;
mod secplus_v1;
mod secplus_v2;
mod sheriff_cfm;
mod smc5326;
mod somfy_keytis;
mod somfy_telis;
mod star_line;
mod subaru;
mod subaru_v1;
mod suzuki_ts002;
mod telcoma_edge;
mod tesla_charge;
mod toyota;
mod toyota_foxfw;
mod treadmill37;
mod tx_copies;
mod urmet;
mod vag;
mod vag_polo;
mod volvo_s40;
mod vw_1;
mod x10;

/// Protocol timing constants.
#[derive(Debug, Clone, Copy)]
pub struct ProtocolTiming {
    pub te_short: u32,
    pub te_long: u32,
    pub te_delta: u32,
    pub min_count_bit: usize,
}

/// A decoder that runs on every band (0 = any).
pub const ANY_FREQUENCY: &[u32] = &[0];

/// Display name for PSA frames pending a key search (KAT `PSA_UNCHECKED_NAME`).
pub const PSA_UNCHECKED_NAME: &str = "PSA [unchecked]";

/// Whether a capture at `frequency` goes to a decoder with these
/// `supported_frequencies()`: within 2 % of an entry, or always for `0`.
pub fn frequency_supported(supported: &[u32], frequency: u32) -> bool {
    supported.iter().any(|&f| f == 0 || f.abs_diff(frequency) < f / 50)
}

/// A rolling code's next press: its counter moved.
pub fn counter_moved(from: &DecodedSignal, sent: &DecodedSignal) -> bool {
    sent.counter.is_some() && sent.counter != from.counter
}

/// Trait for protocol decoders. Each is a state machine fed `(level, duration)`
/// pulse pairs; `feed` returns `Some` on a complete, valid frame.
pub trait ProtocolDecoder: Send + Sync {
    fn name(&self) -> &'static str;
    fn timing(&self) -> ProtocolTiming;
    fn timing_variants(&self) -> Vec<ProtocolTiming> {
        Vec::new()
    }
    fn supported_frequencies(&self) -> &[u32];
    fn reset(&mut self);
    fn feed(&mut self, level: bool, duration_us: u32) -> Option<DecodedSignal>;
    fn flush(&mut self) -> Option<DecodedSignal> {
        None
    }
    fn reads_frames_of(&self) -> Option<&'static str> {
        None
    }
    fn supports_encoding(&self) -> bool;
    fn encode(&self, decoded: &DecodedSignal, button: u8) -> Option<Vec<LevelDuration>>;
    fn encode_next(&self, decoded: &DecodedSignal) -> Option<Vec<LevelDuration>> {
        self.encode(decoded, decoded.button.unwrap_or(0))
    }
    fn sent_signal(&self, _decoded: &DecodedSignal, _button: u8) -> Option<DecodedSignal> {
        None
    }
    fn advances(&self, from: &DecodedSignal, sent: &DecodedSignal) -> bool {
        counter_moved(from, sent)
    }
    #[allow(clippy::wrong_self_convention)]
    fn from_flipper_key(&self, _key: &FlipperKey) -> Option<DecodedSignal> {
        None
    }
    fn to_flipper_key(&self, _decoded: &DecodedSignal) -> Option<FlipperKey> {
        None
    }
    fn set_report_unchecked(&mut self, _on: bool) {}
    fn key_file_pulses(&self, _key: &FlipperKey) -> Option<Vec<LevelDuration>> {
        None
    }
    fn key_file_from_pulses(&self, _pulses: &[LevelDuration]) -> Option<FlipperKey> {
        None
    }
}

/// Native button label for a protocol+code. Empty in the lean core.
pub fn native_button_name(_protocol: &str, _code: u8) -> Option<&'static str> {
    None
}

/// Metadata for a protocol display name (KAT's `protocol_info`). Backed by the
/// lean `info::lookup`, which returns None until the full `info::ALL` is wired.
pub fn protocol_info(name: &str) -> Option<&'static info::ProtocolInfo> {
    info::lookup(name)
}

pub use keeloq_barriers::is_keeloq_non_car;

/// A decode as the registry reports it: the display name and the signal.
pub type Decode = (String, DecodedSignal);

/// The registered decoders.
pub struct ProtocolRegistry {
    decoders: Vec<Box<dyn ProtocolDecoder>>,
    /// Per-decoder enable mask (all true by default). A live receiver can narrow this
    /// to just the decoders matching the active radio preset so it doesn't feed a
    /// whole burst to 155 decoders — far faster, and it keeps wrong-modulation garbage
    /// away from decoders that could misbehave on it.
    enabled: Vec<bool>,
}

impl Default for ProtocolRegistry {
    fn default() -> Self {
        Self::new()
    }
}

impl ProtocolRegistry {
    pub fn new() -> Self {
        let decoders: Vec<Box<dyn ProtocolDecoder>> = vec![
            Box::new(kia_v0::KiaV0Decoder::new()),
            Box::new(kia_v1::KiaV1Decoder::new()),
            Box::new(kia_v2::KiaV2Decoder::new()),
            Box::new(kia_v3_v4::KiaV3V4Decoder::new()),
            Box::new(kia_v5::KiaV5Decoder::new()),
            Box::new(kia_v6::KiaV6Decoder::new()),
            Box::new(kia_v7::KiaV7Decoder::new()),
            Box::new(vag::VagDecoder::new()),
            Box::new(ford_v0::FordV0Decoder::new()),
            Box::new(ford_v1::FordV1Decoder::new()),
            Box::new(ford_v3::FordV3Decoder::new()),
            Box::new(ford_v2::FordV2Decoder::new()),
            Box::new(honda_v5::HondaV5Decoder::new()),
            Box::new(honda_static::HondaStaticDecoder::new()),
            Box::new(honda_v1::HondaV1Decoder::new()),
            Box::new(subaru::SubaruDecoder::new()),
            Box::new(subaru_v1::SubaruV1Decoder::new()),
            Box::new(fiat_v0::FiatV0Decoder::new()),
            Box::new(fiat_v1::FiatV1Decoder::new()),
            Box::new(fiat_marelli::FiatMarelliDecoder::new()),
            Box::new(scher_khan::ScherKhanDecoder::new()),
            Box::new(star_line::StarLineDecoder::new()),
            Box::new(sheriff_cfm::SheriffCfmDecoder::new()),
            Box::new(keeloq::KeeloqDecoder::new()),
            Box::new(psa::PsaDecoder::new()),
            Box::new(chrysler_v0::ChryslerV0Decoder::new()),
            Box::new(honda_v2::HondaV2Decoder::new()),
            Box::new(land_rover_rke::LandRoverRkeDecoder::new()),
            Box::new(mazda_v0::MazdaV0Decoder::new()),
            Box::new(mazda_siemens::MazdaSiemensDecoder::new()),
            Box::new(mitsubishi_v0::MitsubishiV0Decoder::new()),
            Box::new(porsche_cayenne::PorscheCayenneDecoder::new()),
            Box::new(toyota::ToyotaDecoder::new()),
            Box::new(bmw::BmwDecoder::new()),
            Box::new(mazda_v2::MazdaV2Decoder::new()),
            Box::new(mercedes_v0::MercedesV0Decoder::new()),
            Box::new(mercedes_v1::MercedesV1Decoder::new()),
            Box::new(opel_v1::OpelV1Decoder::new()),
            Box::new(renault_v1::RenaultV1Decoder::new()),
            Box::new(renault_v0::RenaultV0Decoder::new()),
            Box::new(renault_v1_arf::RenaultV1ArfDecoder::new()),
            Box::new(fiat_v2::FiatV2Decoder::new()),
            Box::new(gm::GmDecoder::new()),
            Box::new(datsun_lada::DatsunLadaDecoder::new()),
            Box::new(beninca_arc::BenincaArcDecoder::new()),
            Box::new(kinggates_stylo_4k::KingGatesStylo4kDecoder::new()),
            Box::new(jarolift::JaroliftDecoder::new()),
            Box::new(faac_slh::FaacSlhDecoder::new()),
            Box::new(secplus_v2::SecPlusV2Decoder::new()),
            Box::new(somfy_keytis::SomfyKeytisDecoder::new()),
            Box::new(somfy_telis::SomfyTelisDecoder::new()),
            Box::new(secplus_v1::SecPlusV1Decoder::new()),
            Box::new(alutech_at_4n::AlutechAt4nDecoder::new()),
            Box::new(nice_flor_s::NiceFlorSDecoder::new()),
            Box::new(ditec_gol4::DitecGol4Decoder::new()),
            Box::new(came_atomo::CameAtomoDecoder::new()),
            Box::new(power_smart::PowerSmartDecoder::new()),
            Box::new(urmet::UrmetDecoder::new()),
            Box::new(revers_rb2::ReversRb2Decoder::new()),
            Box::new(telcoma_edge::TelcomaEdgeDecoder::new()),
            Box::new(phoenix_v2::PhoenixV2Decoder::new()),
            Box::new(dooya::DooyaDecoder::new()),
            Box::new(roger::RogerDecoder::new()),
            Box::new(hay21::Hay21Decoder::new()),
            Box::new(allstar_firefly::AllstarFireflyDecoder::new()),
            Box::new(marantec::MarantecDecoder::new()),
            Box::new(hormann::HormannDecoder::new()),
            Box::new(nero_radio::NeroRadioDecoder::new()),
            Box::new(nero_sketch::NeroSketchDecoder::new()),
            Box::new(ido::IdoDecoder::new()),
            Box::new(dickert_mahs::DickertMahsDecoder::new()),
            Box::new(doitrand::DoitrandDecoder::new()),
            Box::new(mastercode::MastercodeDecoder::new()),
            Box::new(marantec24::Marantec24Decoder::new()),
            Box::new(clemsa::ClemsaDecoder::new()),
            Box::new(bett::BettDecoder::new()),
            Box::new(elplast::ElplastDecoder::new()),
            Box::new(ansonic::AnsonicDecoder::new()),
            Box::new(hormann_bisecur::HormannBiSecurDecoder::new()),
            Box::new(gangqi::GangQiDecoder::new()),
            Box::new(hollarm::HollarmDecoder::new()),
            Box::new(cardin_s508::CardinS508Decoder::new()),
            Box::new(holtek::HoltekDecoder::new()),
            Box::new(came_twee::CameTweeDecoder::new()),
            Box::new(megacode::MegaCodeDecoder::new()),
            Box::new(chamberlain_code::ChamberlainCodeDecoder::new()),
            Box::new(gate_tx::GateTxDecoder::new()),
            Box::new(holtek_ht12x::HoltekHt12xDecoder::new()),
            Box::new(came::CameDecoder::new()),
            Box::new(prastel::PrastelDecoder::new()),
            Box::new(nice_flo::NiceFloDecoder::new()),
            Box::new(linear::LinearDecoder::new()),
            Box::new(linear_delta3::LinearDelta3Decoder::new()),
            Box::new(smc5326::Smc5326Decoder::new()),
            Box::new(princeton::PrincetonDecoder::new()),
            Box::new(freezer::FreezerDecoder::new()),
            Box::new(faac_tm::FaacTmDecoder::new()),
            Box::new(proteco::ProtecoDecoder::new()),
            Box::new(honeywell::HoneywellDecoder::new()),
            Box::new(magellan::MagellanDecoder::new()),
            Box::new(x10::X10Decoder::new()),
            Box::new(honeywell_wdb::HoneywellWdbDecoder::new()),
            Box::new(legrand::LegrandDecoder::new()),
            Box::new(doorbell32::Doorbell32Decoder::new()),
            Box::new(intertechno_v3::IntertechnoV3Decoder::new()),
            Box::new(keyfinder::KeyFinderDecoder::new()),
            Box::new(treadmill37::Treadmill37Decoder::new()),
            Box::new(nord_ice::NordIceDecoder::new()),
            Box::new(feron::FeronDecoder::new()),
            Box::new(keyfinder2::KeyFinder2Decoder::new()),
            Box::new(vag_polo::VagPoloDecoder::new()),
            Box::new(chevrolet_v0::ChevroletV0Decoder::new()),
            Box::new(tesla_charge::TeslaChargeDecoder::new()),
            Box::new(hyundai_kia_rio::HyundaiKiaRioDecoder::new()),
            Box::new(santa_fe::SantaFeDecoder::new()),
            Box::new(hitag2_rke::Hitag2RkeDecoder::new()),
            Box::new(nidec_rke::NidecRkeDecoder::new()),
            Box::new(renault_v4::RenaultV4Decoder::new()),
            Box::new(ducato_v0::DucatoV0Decoder::new()),
            Box::new(renault_v2::RenaultV2Decoder::new()),
            Box::new(opel_v0::OpelV0Decoder::new()),
            Box::new(honda_v6::HondaV6Decoder::new()),
            Box::new(honda_v4::HondaV4Decoder::new()),
            Box::new(honda_v7::HondaV7Decoder::new()),
            Box::new(honda_v9::HondaV9Decoder::new()),
            Box::new(honda_v2_v3::HondaV2V3Decoder::new()),
            Box::new(honda_v10::HondaV10Decoder::new()),
            Box::new(mitsubishi_v1::MitsubishiV1Decoder::new()),
            Box::new(kia_mobis::KiaMobisDecoder::new()),
            Box::new(kia_denso::KiaDensoDecoder::new()),
            Box::new(kia_forte::KiaForteDecoder::new()),
            Box::new(gm_rfa::GmRfaDecoder::new()),
            Box::new(isuzu_rolling::IsuzuRollingDecoder::new()),
            Box::new(isuzu_static::IsuzuStaticDecoder::new()),
            Box::new(suzuki_ts002::SuzukiTs002Decoder::new()),
            Box::new(opel_rolling::OpelRollingDecoder::new()),
            Box::new(renault_one_button::RenaultOneButtonDecoder::new()),
            Box::new(volvo_s40::VolvoS40Decoder::new()),
            Box::new(lexus_ux::LexusUxDecoder::new()),
            Box::new(psa_two_button::PsaTwoButtonDecoder::new()),
            Box::new(vw_1::Vw1Decoder::new()),
            Box::new(ldv_v0::LdvV0Decoder::new()),
            Box::new(lexus_v0::LexusV0Decoder::new()),
            Box::new(mazda_v1::MazdaV1Decoder::new()),
            Box::new(nissan_v0::NissanV0Decoder::new()),
            Box::new(toyota_foxfw::ToyotaFoxfwDecoder::new()),
            Box::new(bmw_v2::BmwV2Decoder::new()),
            Box::new(bmw_v3::BmwV3Decoder::new()),
            Box::new(audi_v3::AudiV3Decoder::new()),
            Box::new(bmw_cas3::BmwCas3Decoder::new()),
            Box::new(audi::AudiDecoder::new()),
            Box::new(mazda_infinity::MazdaInfinityDecoder::new()),
            Box::new(renault_v3::RenaultV3Decoder::new()),
            Box::new(fiat_multi::FiatMultiDecoder::new()),
            Box::new(hyundai::HyundaiDecoder::new()),
        ];
        let enabled = vec![true; decoders.len()];
        Self { decoders, enabled }
    }

    /// Enable every decoder (the default).
    pub fn enable_all(&mut self) {
        for e in self.enabled.iter_mut() {
            *e = true;
        }
    }

    /// Narrow the active set to decoders whose protocol declares `preset_name` among
    /// its presets in `info` (decoders with no preset metadata stay enabled, so nothing
    /// is lost by accident). Lets a live receiver decode only the modulations that can
    /// possibly match the radio's current preset.
    pub fn enable_for_preset(&mut self, preset_name: &str) {
        let decoders = &self.decoders;
        let enabled = &mut self.enabled;
        for (i, d) in decoders.iter().enumerate() {
            enabled[i] = match info::lookup(d.name()) {
                Some(inf) => {
                    inf.presets.is_empty() || inf.presets.iter().any(|p| p.name == preset_name)
                }
                None => true,
            };
        }
    }

    /// Feed one pulse to every enabled decoder on `frequency`; collect the frames.
    pub fn feed(&mut self, level: bool, duration_us: u32, frequency: u32) -> Vec<Decode> {
        let mut out = Vec::new();
        let decoders = &mut self.decoders;
        let enabled = &self.enabled;
        for (i, d) in decoders.iter_mut().enumerate() {
            if !enabled[i] {
                continue;
            }
            if !frequency_supported(d.supported_frequencies(), frequency) {
                continue;
            }
            if let Some(sig) = d.feed(level, duration_us) {
                let name = sig
                    .protocol_display_name
                    .clone()
                    .unwrap_or_else(|| d.name().to_string());
                out.push((name, sig));
            }
        }
        out
    }

    /// Feed a whole recorded stream, as the app imports a capture.
    pub fn process_signal_stream(&mut self, pairs: &[LevelDuration], frequency: u32) -> Vec<Decode> {
        self.reset();
        let mut out = Vec::new();
        for p in pairs {
            out.extend(self.feed(p.level, p.duration_us, frequency));
        }
        for d in self.decoders.iter_mut() {
            if let Some(sig) = d.flush() {
                let name = sig
                    .protocol_display_name
                    .clone()
                    .unwrap_or_else(|| d.name().to_string());
                out.push((name, sig));
            }
        }
        out
    }

    /// End-of-burst flush: some decoders (PSA, Fiat V1/V2, Mercedes V1, Renault V1,
    /// Chevrolet V0, VW, several Kia/Lexus/Opel/Isuzu …) only emit their decoded
    /// frame on `flush()`, not on `feed()`. A live receiver must call this after
    /// each burst or those protocols never surface.
    pub fn flush(&mut self) -> Vec<Decode> {
        let mut out = Vec::new();
        let decoders = &mut self.decoders;
        let enabled = &self.enabled;
        for (i, d) in decoders.iter_mut().enumerate() {
            if !enabled[i] {
                continue;
            }
            if let Some(sig) = d.flush() {
                let name = sig
                    .protocol_display_name
                    .clone()
                    .unwrap_or_else(|| d.name().to_string());
                out.push((name, sig));
            }
        }
        out
    }

    pub fn reset(&mut self) {
        for d in self.decoders.iter_mut() {
            d.reset();
        }
    }

    /// A decoder by registry name (ASCII case-insensitive).
    pub fn get(&self, name: &str) -> Option<&dyn ProtocolDecoder> {
        self.decoders
            .iter()
            .find(|d| d.name().eq_ignore_ascii_case(name))
            .map(|b| b.as_ref())
    }

    pub fn names(&self) -> Vec<&'static str> {
        self.decoders.iter().map(|d| d.name()).collect()
    }
}
