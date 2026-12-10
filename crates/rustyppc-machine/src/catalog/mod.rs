//! Declarative hardware metadata registries driving configuration validation and UI discovery.

pub mod device;
pub mod machine;
pub mod personality;
pub mod storage;
pub mod video;

/// Registers all built-in device descriptors into `catalog`.
pub fn register_default_devices(catalog: &mut device::DeviceCatalog) {
    let _ = catalog.register(&storage::ATA_DISK_DESCRIPTOR);
    let _ = catalog.register(&storage::ATAPI_CDROM_DESCRIPTOR);
    let _ = catalog.register(&storage::SCSI_DISK_DESCRIPTOR);
    let _ = catalog.register(&storage::SCSI_CDROM_DESCRIPTOR);
    let _ = catalog.register(&storage::FLOPPY_DRIVE_DESCRIPTOR);
    let _ = catalog.register(&video::ATI_RAGE_PRO_DESCRIPTOR);
    let _ = catalog.register(&personality::WHISPER_AUDIO_CARD_DESCRIPTOR);
}
