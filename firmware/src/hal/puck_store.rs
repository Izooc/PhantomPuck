// SPDX-License-Identifier: AGPL-3.0-only
//! Flash-backed persistence for the ESP32-S3 puck.
//!
//! The word layout and version migration live in the pure-Rust, host-tested
//! [`puck_protocol::puck_store`] module. This wrapper only performs the
//! ESP32-S3 flash read/erase/write.
//!
//! Stores the four 24-byte bond records, the selected USB presentation mode,
//! per-slot gyro calibration, remap tables, the Switch Pro user-calibration
//! mirror, and the persisted radio settings in the final 4 KiB flash sector,
//! protected by a magic word, version, and FNV-1a checksum.

use esp_hal::flash::Flash;

/// Data restored from the persistent puck sector.
pub use puck_protocol::puck_store::Persisted;

/// Computes the sector offset used for persistent storage.
#[must_use]
pub fn bond_sector_offset(capacity: usize) -> Option<u32> {
    puck_protocol::puck_store::sector_offset(capacity)
}

/// Loads the persisted state from the final flash sector.
///
/// Returns `None` when the sector is erased, corrupt, or unreadable.
/// Older layout versions remain readable with defaults for newer fields.
pub fn load(flash: &mut Flash<'_, esp_hal::Blocking>, offset: u32) -> Option<Persisted> {
    let mut words = [0u32; puck_protocol::puck_store::TOTAL_WORDS];
    flash.read(offset, &mut words).ok()?;
    puck_protocol::puck_store::decode(&words)
}

/// Writes the persisted state to the final flash sector.
///
/// Returns `true` when the erase and write both succeeded.
pub fn save(flash: &mut Flash<'_, esp_hal::Blocking>, offset: u32, state: &Persisted) -> bool {
    let words = puck_protocol::puck_store::encode(state);
    unsafe {
        if flash
            .erase(offset, offset + puck_protocol::puck_store::SECTOR_SIZE)
            .is_err()
        {
            return false;
        }
        flash.write(offset, &words).is_ok()
    }
}
