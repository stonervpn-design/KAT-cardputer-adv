//! Per-protocol metadata — the lean `no_std` subset KAT's decoders need to
//! declare their `INFO`. KAT's full `info.rs` carries a static `ALL` table that
//! references *every* protocol module; that returns once all modules are present.
//! `Coding`/`Rf` mirror `crate::capture::{ModulationType, RfModulation}`.

use crate::radio::preset::PresetDef;

/// `Coding`/`Rf` are KAT's `capture` modulation enums, as in upstream `info.rs`.
pub use crate::capture::{ModulationType as Coding, RfModulation as Rf};

/// What a protocol's remotes operate; decides the transmit menu.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Category {
    /// Car keyfob or car alarm.
    Vehicle,
    /// Garage door, gate, barrier or shutter remote.
    Gate,
}

/// Label for a protocol's native button code; None = KAT's generic names.
pub type ButtonNames = fn(name: &str, code: u8) -> Option<&'static str>;

/// Static facts about one protocol, or one display variant of it.
#[derive(Debug)]
pub struct ProtocolInfo {
    pub name: &'static str,
    pub decoder: &'static str,
    pub aliases: &'static [&'static str],
    pub name_prefix: Option<&'static str>,
    pub encoding: Coding,
    pub rf: Rf,
    pub encryption: &'static str,
    pub make: &'static str,
    pub category: Category,
    pub buttons: Option<ButtonNames>,
    pub presets: &'static [&'static PresetDef],
}

impl ProtocolInfo {
    /// Native label for a button code (None = KAT's generic names apply).
    pub fn button_name(&self, display_name: &str, code: u8) -> Option<&'static str> {
        self.buttons.and_then(|f| f(strip_variant(display_name), code))
    }
}

/// A display name without its " [variant]" suffix (KeeLoq's labels depend on the
/// manufacturer carried in it).
pub fn strip_variant(name: &str) -> &str {
    match name.find(" [") {
        Some(i) => &name[..i],
        None => name,
    }
}

/// Every compiled protocol's static metadata, for name/button lookup.
pub static ALL: &[&ProtocolInfo] = &[
    &super::allstar_firefly::INFO,
    &super::alutech_at_4n::INFO,
    &super::ansonic::INFO,
    &super::audi::INFO,
    &super::audi_v1::INFO,
    &super::audi_v2::INFO,
    &super::audi_v3::INFO,
    &super::beninca_arc::INFO,
    &super::bett::INFO,
    &super::bmw::INFO,
    &super::bmw_cas3::INFO,
    &super::bmw_v2::INFO,
    &super::bmw_v3::INFO,
    &super::came::INFO,
    &super::came_atomo::INFO,
    &super::came_twee::INFO,
    &super::cardin_s508::INFO,
    &super::chamberlain_code::INFO,
    &super::chevrolet_v0::INFO,
    &super::chrysler_v0::INFO,
    &super::clemsa::INFO,
    &super::datsun_lada::INFO,
    &super::dickert_mahs::INFO,
    &super::ditec_gol4::INFO,
    &super::doitrand::INFO,
    &super::doorbell32::INFO,
    &super::dooya::INFO,
    &super::ducato_v0::INFO,
    &super::elplast::INFO,
    &super::faac_slh::INFO,
    &super::faac_tm::INFO,
    &super::feron::INFO,
    &super::fiat_marelli::INFO,
    &super::fiat_multi::INFO,
    &super::fiat_v0::INFO,
    &super::fiat_v1::INFO,
    &super::fiat_v2::INFO,
    &super::ford_v0::INFO,
    &super::ford_v1::INFO,
    &super::ford_v2::INFO,
    &super::ford_v3::INFO,
    &super::freezer::INFO,
    &super::gangqi::INFO,
    &super::gate_tx::INFO,
    &super::gm::INFO,
    &super::gm_rfa::INFO,
    &super::hay21::INFO,
    &super::hitag2_rke::INFO,
    &super::hollarm::INFO,
    &super::holtek::INFO,
    &super::holtek_ht12x::INFO,
    &super::honda_static::INFO,
    &super::honda_v1::INFO,
    &super::honda_v10::INFO,
    &super::honda_v2::INFO,
    &super::honda_v2_v3::INFO,
    &super::honda_v4::INFO,
    &super::honda_v5::INFO,
    &super::honda_v6::INFO,
    &super::honda_v7::INFO,
    &super::honda_v8::INFO,
    &super::honda_v9::INFO,
    &super::honeywell::INFO,
    &super::honeywell_wdb::INFO,
    &super::hormann::INFO,
    &super::hormann_bisecur::INFO,
    &super::hyundai::INFO,
    &super::hyundai_kia_rio::INFO,
    &super::ido::INFO,
    &super::intertechno_v3::INFO,
    &super::isuzu_rolling::INFO,
    &super::isuzu_static::INFO,
    &super::jarolift::INFO,
    &super::keeloq::INFO,
    &super::keyfinder::INFO,
    &super::keyfinder2::INFO,
    &super::kia_denso::INFO,
    &super::kia_forte::INFO,
    &super::kia_mobis::INFO,
    &super::kia_v0::INFO,
    &super::kia_v1::INFO,
    &super::kia_v2::INFO,
    &super::kia_v3_v4::INFO,
    &super::kia_v5::INFO,
    &super::kia_v6::INFO,
    &super::kia_v7::INFO,
    &super::kinggates_stylo_4k::INFO,
    &super::land_rover_rke::INFO,
    &super::ldv_v0::INFO,
    &super::legrand::INFO,
    &super::lexus_ux::INFO,
    &super::lexus_v0::INFO,
    &super::linear::INFO,
    &super::linear_delta3::INFO,
    &super::magellan::INFO,
    &super::marantec::INFO,
    &super::marantec24::INFO,
    &super::mastercode::INFO,
    &super::mazda_infinity::INFO,
    &super::mazda_siemens::INFO,
    &super::mazda_v0::INFO,
    &super::mazda_v1::INFO,
    &super::mazda_v2::INFO,
    &super::megacode::INFO,
    &super::mercedes_v0::INFO,
    &super::mercedes_v1::INFO,
    &super::mitsubishi_v0::INFO,
    &super::mitsubishi_v1::INFO,
    &super::nero_radio::INFO,
    &super::nero_sketch::INFO,
    &super::nice_flo::INFO,
    &super::nice_flor_s::INFO,
    &super::nidec_rke::INFO,
    &super::nissan_v0::INFO,
    &super::nord_ice::INFO,
    &super::opel_rolling::INFO,
    &super::opel_v0::INFO,
    &super::opel_v1::INFO,
    &super::phoenix_v2::INFO,
    &super::porsche_cayenne::INFO,
    &super::power_smart::INFO,
    &super::prastel::INFO,
    &super::princeton::INFO,
    &super::proteco::INFO,
    &super::psa::INFO,
    &super::psa_two_button::INFO,
    &super::renault_one_button::INFO,
    &super::renault_v0::INFO,
    &super::renault_v1::INFO,
    &super::renault_v1_arf::INFO,
    &super::renault_v2::INFO,
    &super::renault_v3::INFO,
    &super::renault_v4::INFO,
    &super::revers_rb2::INFO,
    &super::roger::INFO,
    &super::santa_fe::INFO,
    &super::scher_khan::INFO,
    &super::secplus_v1::INFO,
    &super::secplus_v2::INFO,
    &super::sheriff_cfm::INFO,
    &super::smc5326::INFO,
    &super::somfy_keytis::INFO,
    &super::somfy_telis::INFO,
    &super::star_line::INFO,
    &super::subaru::INFO,
    &super::subaru_v1::INFO,
    &super::suzuki_ts002::INFO,
    &super::telcoma_edge::INFO,
    &super::tesla_charge::INFO,
    &super::toyota::INFO,
    &super::toyota_foxfw::INFO,
    &super::treadmill37::INFO,
    &super::urmet::INFO,
    &super::vag::INFO,
    &super::vag_polo::INFO,
    &super::volvo_s40::INFO,
    &super::vw_1::INFO,
    &super::x10::INFO,
];

/// Metadata for a display name: matched by name, decoder, alias or prefix.
pub fn lookup(name: &str) -> Option<&'static ProtocolInfo> {
    let n = strip_variant(name);
    ALL.iter().copied().find(|i| {
        i.name == n
            || i.decoder == n
            || i.aliases.contains(&n)
            || i.name_prefix.is_some_and(|p| n.starts_with(p))
    })
}

/// What a protocol module needs to declare its `INFO`.
pub(super) mod prelude {
    pub(in crate::protocols) use super::{Category, Coding, ProtocolInfo, Rf};
    pub(in crate::protocols) use crate::radio::preset::{
        AM101, AM270, AM650, F2, F3, F4, FM12K, FM14K, FM20K, FM238, FM476, HONDA1,
    };
}
