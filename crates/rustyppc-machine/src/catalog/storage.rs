//! Built-in storage device descriptors for IDE/ATA, ATAPI, and SCSI-2 drives.

use crate::catalog::device::{
    BusKind, DeviceCategory, DeviceDescriptor, DeviceId, ParamDefault, ParamKind, ParamSpec,
};

/// Stable device identifier for a fixed ATA-4 hard disk attached to an IDE slot.
pub const ATA_DISK_ID: DeviceId = DeviceId("storage.ata-disk");

/// Stable device identifier for a removable ATAPI CD-ROM drive attached to an IDE slot.
pub const ATAPI_CDROM_ID: DeviceId = DeviceId("storage.atapi-cdrom");

/// Stable device identifier for a fixed SCSI-2 hard disk attached to a SCSI target ID slot.
pub const SCSI_DISK_ID: DeviceId = DeviceId("storage.scsi-disk");

/// Stable device identifier for a removable SCSI-2 CD-ROM drive attached to a SCSI target ID slot.
pub const SCSI_CDROM_ID: DeviceId = DeviceId("storage.scsi-cdrom");

const DISK_PARAMS: [ParamSpec; 2] = [
    ParamSpec {
        key: "image",
        label: "Disk Image",
        kind: ParamKind::Path,
        required: true,
        default: None,
    },
    ParamSpec {
        key: "read_only",
        label: "Read-Only",
        kind: ParamKind::Bool,
        required: false,
        default: Some(ParamDefault::Bool(false)),
    },
];

const CDROM_PARAMS: [ParamSpec; 2] = [
    ParamSpec {
        key: "image",
        label: "Disc Image",
        kind: ParamKind::Path,
        required: false,
        default: None,
    },
    ParamSpec {
        key: "read_only",
        label: "Read-Only",
        kind: ParamKind::Bool,
        required: false,
        default: Some(ParamDefault::Bool(true)),
    },
];

/// Declarative descriptor for an ATA-4 hard disk (`512`-byte sectors).
pub const ATA_DISK_DESCRIPTOR: DeviceDescriptor = DeviceDescriptor {
    id: ATA_DISK_ID,
    name: "ATA-4 Hard Disk",
    category: DeviceCategory::Storage,
    bus: BusKind::IDE,
    params: &DISK_PARAMS,
};

/// Declarative descriptor for an ATAPI CD-ROM drive (`2048`-byte sectors, removable media).
pub const ATAPI_CDROM_DESCRIPTOR: DeviceDescriptor = DeviceDescriptor {
    id: ATAPI_CDROM_ID,
    name: "ATAPI CD-ROM Drive",
    category: DeviceCategory::Storage,
    bus: BusKind::IDE,
    params: &CDROM_PARAMS,
};

/// Declarative descriptor for a SCSI-2 direct-access hard disk (`512`-byte sectors).
pub const SCSI_DISK_DESCRIPTOR: DeviceDescriptor = DeviceDescriptor {
    id: SCSI_DISK_ID,
    name: "SCSI-2 Hard Disk",
    category: DeviceCategory::Storage,
    bus: BusKind::SCSI,
    params: &DISK_PARAMS,
};

/// Declarative descriptor for a SCSI-2 CD-ROM drive (`2048`/`512`-byte sectors, removable media).
pub const SCSI_CDROM_DESCRIPTOR: DeviceDescriptor = DeviceDescriptor {
    id: SCSI_CDROM_ID,
    name: "SCSI-2 CD-ROM Drive",
    category: DeviceCategory::Storage,
    bus: BusKind::SCSI,
    params: &CDROM_PARAMS,
};
