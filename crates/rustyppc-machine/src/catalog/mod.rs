//! Declarative hardware metadata registries driving configuration validation and UI discovery.

pub mod device;
pub mod machine;
pub mod storage;

/// Registers all built-in device descriptors into `catalog`.
pub fn register_default_devices(catalog: &mut device::DeviceCatalog) {
    let _ = catalog.register(&storage::ATA_DISK_DESCRIPTOR);
    let _ = catalog.register(&storage::ATAPI_CDROM_DESCRIPTOR);
}
