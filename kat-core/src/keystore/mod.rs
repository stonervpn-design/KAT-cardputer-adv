//! Embedded keystore (`no_std`): the binary key blob and its decoder-facing
//! parse/query API. KAT's user-file loaders (`std::fs`) and the `USER_ENTRIES`
//! `OnceLock` are dropped for the firmware — the on-device user keystore is empty
//! until a storage backend is wired in; the embedded keys are always available.
//! The blob format and the pure parse/query functions are KAT's, unchanged.

use crate::prelude::*;

mod embedded;

/// PSA BSI cipher key KAT ships (`keystore::PSA_BSI_TABLE`).
pub const PSA_BSI_TABLE: [u8; 16] =
    [0xA3, 0x55, 0x85, 0x67, 0xB4, 0x73, 0x11, 0x9D, 0x6A, 0xCC, 0xD0, 0x43, 0xF1, 0x2B, 0x7C, 0xB8];

/// Learning-type ids that are KeeLoq manufacturer keys.
const KEELOQ_MF_TYPES: &[u32] = &[0, 1, 2, 10, 20];

const KEY_ENTRY_NAMES: &[&str] = &[
    "KGB/Subaru",
    "Magic_2",
    "IronLogic",
    "Stilmatic",
    "Pandora_Test_Debug_2",
    "Rosh",
    "Dea_Mio",
    "Leopard",
    "Sheriff",
    "Cenmax",
    "Centurion",
    "Guard_RF-311A",
    "Pandora_PRO",
    "Cardin_S449",
    "Pandora_DEA",
    "Pandora_GIBIDI",
    "Pandora_MCODE",
    "Pandora_Unknown_1",
    "Pandora_SUZUKI",
    "Harpoon",
    "Gibidi",
    "Pandora_Unknown_2",
    "Jarolift",
    "KEY",
    "Novoferm",
    "Pandora_SUBARU",
    "Pecinin",
    "Merlin",
    "Pandora_M101",
    "IL-100(Smart)",
    "Pantera_CLK",
    "Kingates_Stylo4k",
    "Monarch",
    "Aprimatic",
    "NICE_MHOUSE",
    "BFT",
    "Pantera",
    "KIAV5",
    "FAAC_SLH",
    "Alligator_S-275",
    "NICE_Smilo",
    "SL_A6-A9/Tomahawk_9010",
    "Motorline",
    "KIAV6A",
    "Tomahawk_TZ-9030",
    "Cenmax_St-7",
    "Pantera_XS/Jaguar",
    "APS-1100_APS-2550",
    "Reff",
    "KIAV6B",
    "Beninca_ARC",
    "Tomahawk_Z,X_3-5",
    "Sommer",
    "Pandora_PRO2",
    "DoorHan",
    "EcoStar",
    "JCM_Tech",
    "Faraon",
    "Came_Space",
    "Magic_4",
    "SL_A2-A4",
    "Elmes_Poland",
    "Normstahl",
    "KIA",
    "GSN",
    "Mutanco_Mutancode",
    "Cenmax_St-5",
    "Magic_3",
    "Partisan_RX",
    "Steelmate",
    "Teco",
    "ZX-730-750-1055",
    "Jolly_Motors",
    "Beninca",
    "Mongoose",
    "Alligator",
    "Comunello",
    "SL_B6,B9_dop",
    "FAAC_RC,XT",
    "Genius_Bravo",
    "Rossi",
    "DTM_Neo",
    "Star Line",
];

const MAGIC: &[u8; 4] = b"KATK";
const VAG_TAG: &[u8; 4] = b"VAG ";
const VAG_SIZE: usize = 64;
const ENTRY_SIZE: usize = 4 + 8; // u32 type + u64 key

/// Parsed keystore blob: the (type, key) entries and the raw VAG byte block.
pub struct ParsedKeystore {
    pub entries: Vec<(u32, u64)>,
    pub vag_bytes: Vec<u8>,
}

/// On-device user keystore: empty until a storage backend is wired in (KAT's
/// `USER_ENTRIES` OnceLock, populated from `std::fs`, is dropped for the firmware).
fn user_entries() -> &'static [(String, u32, u64)] {
    &[]
}

/// The embedded keystore blob.
pub fn embedded_blob() -> &'static [u8] {
    embedded::KEYSTORE_BLOB
}

pub fn parse_blob(blob: &[u8]) -> Option<ParsedKeystore> {
    if blob.len() < 4 || &blob[0..4] != MAGIC {
        return None;
    }
    let n = u16::from_le_bytes(blob[4..6].try_into().ok()?) as usize;
    let mut off = 6;
    let mut entries = Vec::with_capacity(n);
    for _ in 0..n {
        if off + ENTRY_SIZE > blob.len() {
            return None;
        }
        let ty = u32::from_le_bytes(blob[off..off + 4].try_into().ok()?);
        let key = u64::from_le_bytes(blob[off + 4..off + 12].try_into().ok()?);
        entries.push((ty, key));
        off += ENTRY_SIZE;
    }
    if off + 4 + VAG_SIZE > blob.len() || &blob[off..off + 4] != VAG_TAG {
        return Some(ParsedKeystore {
            entries,
            vag_bytes: Vec::new(),
        });
    }
    off += 4;
    let vag_bytes = blob[off..off + VAG_SIZE].to_vec();
    Some(ParsedKeystore { entries, vag_bytes })
}

pub fn keeloq_mf_keys_with_names() -> Vec<(String, u64)> {
    let blob = embedded_blob();
    let Some(parsed) = parse_blob(blob) else {
        return Vec::new();
    };
    parsed
        .entries
        .iter()
        .enumerate()
        .filter(|(_, (ty, _))| KEELOQ_MF_TYPES.contains(ty))
        .filter_map(|(i, (_, key))| {
            let name = KEY_ENTRY_NAMES.get(i).copied().unwrap_or("?").to_string();
            if *key == 0 {
                None
            } else {
                Some((name, *key))
            }
        })
        .chain(
            user_entries()
                .iter()
                .filter(|(_, ty, key)| KEELOQ_MF_TYPES.contains(ty) && *key != 0)
                .map(|(name, _, key)| (name.clone(), *key)),
        )
        .collect()
}

pub fn keystore_entries_with_names() -> Vec<(String, u32, u64)> {
    let Some(parsed) = parse_blob(embedded_blob()) else {
        return Vec::new();
    };
    parsed
        .entries
        .iter()
        .enumerate()
        .map(|(i, &(ty, key))| {
            let name = KEY_ENTRY_NAMES.get(i).copied().unwrap_or("?").to_string();
            (name, ty, key)
        })
        .chain(user_entries().iter().cloned())
        .collect()
}

pub fn embedded_entries_for_compare() -> Vec<(u32, u64)> {
    parse_blob(embedded_blob()).map(|p| p.entries).unwrap_or_default()
}
