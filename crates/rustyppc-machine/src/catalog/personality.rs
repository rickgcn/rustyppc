//! Built-in metadata descriptors for motherboard personality cards.

use crate::catalog::device::{BusKind, DeviceCategory, DeviceDescriptor, DeviceId};

/// Standard board slot identifier for Gossamer's `PERCH` personality card connector.
pub const PERSONALITY_SLOT: &str = "personality-0";

/// Registered device identifier for Apple's Gossamer Audio I/O (`Whisper`) personality card.
pub const WHISPER_AUDIO_CARD_ID: DeviceId = DeviceId("personality.whisper-audio");

/// Declarative descriptor for Apple's Audio I/O (`Whisper`) personality card (`Screamer` codec,
/// `TDA7433` on I2C `0x45`, and `PERCH` ID EEPROM on I2C `0x53`).
pub const WHISPER_AUDIO_CARD_DESCRIPTOR: DeviceDescriptor = DeviceDescriptor {
    id: WHISPER_AUDIO_CARD_ID,
    name: "Apple Audio I/O Card (Whisper)",
    category: DeviceCategory::Audio,
    bus: BusKind::PERSONALITY,
    params: &[],
};
