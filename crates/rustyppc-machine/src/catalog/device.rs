//! Device metadata descriptors, parameter schemas, and per-instance [`DeviceCatalog`].

use std::collections::BTreeMap;
use std::fmt;

/// Stable bus connector identifier matching expansion slots against compatible devices.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BusKind(pub &'static str);

impl BusKind {
    pub const PCI32: Self = Self("pci32");
    pub const AGP: Self = Self("agp");
    pub const NUBUS: Self = Self("nubus");
    pub const IDE: Self = Self("ide");
    pub const SCSI: Self = Self("scsi");
    pub const FLOPPY: Self = Self("floppy");
    pub const ADB: Self = Self("adb");
    pub const USB: Self = Self("usb");
    pub const PERSONALITY: Self = Self("personality");
    pub const SERIAL: Self = Self("serial");
    pub const ONBOARD: Self = Self("onboard");
}

impl fmt::Display for BusKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.0)
    }
}

/// Stable identifier for a registered chip or peripheral (for example `"video.ati-rage-pro"`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DeviceId(pub &'static str);

impl fmt::Display for DeviceId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.0)
    }
}

/// Functional hardware category used by board slots to restrict compatible devices.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum DeviceCategory {
    Bridge,
    MacIo,
    Video,
    Storage,
    Serial,
    Input,
    Audio,
    Network,
    Pmu,
    Expansion,
}

/// Expected type and value constraints for a single device configuration parameter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamKind {
    Bool,
    Int { min: i64, max: i64 },
    Enum(&'static [&'static str]),
    String,
    Path,
}

/// Static default value stored inside a `const` [`ParamSpec`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamDefault {
    Bool(bool),
    Int(i64),
    Str(&'static str),
}

/// Runtime parameter value supplied inside a machine configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParamValue {
    Bool(bool),
    Int(i64),
    String(String),
}

/// Declarative schema for one configurable parameter exposed by a device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParamSpec {
    pub key: &'static str,
    pub label: &'static str,
    pub kind: ParamKind,
    pub required: bool,
    pub default: Option<ParamDefault>,
}

/// Metadata describing a single pluggable or configurable hardware device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceDescriptor {
    pub id: DeviceId,
    pub name: &'static str,
    pub category: DeviceCategory,
    pub bus: BusKind,
    pub params: &'static [ParamSpec],
}

/// Instance-owned registry of available hardware devices.
#[derive(Debug, Default, Clone)]
pub struct DeviceCatalog {
    entries: BTreeMap<&'static str, &'static DeviceDescriptor>,
}

impl DeviceCatalog {
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers `desc`, returning `false` without overwriting if its [`DeviceId`] already exists.
    pub fn register(&mut self, desc: &'static DeviceDescriptor) -> bool {
        if self.entries.contains_key(desc.id.0) {
            return false;
        }
        self.entries.insert(desc.id.0, desc);
        true
    }

    pub fn get(&self, id: &str) -> Option<&'static DeviceDescriptor> {
        self.entries.get(id).copied()
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Iterates over all registered devices in deterministic [`DeviceId`] order.
    pub fn iter(&self) -> impl Iterator<Item = &'static DeviceDescriptor> + '_ {
        self.entries.values().copied()
    }

    /// Returns all devices compatible with a slot's `bus` and `allowed_categories`.
    ///
    /// An empty `allowed_categories` slice accepts any category on `bus`.
    pub fn compatible_for_slot(
        &self,
        bus: BusKind,
        allowed_categories: &[DeviceCategory],
    ) -> Vec<&'static DeviceDescriptor> {
        self.iter()
            .filter(|d| {
                d.bus == bus
                    && (allowed_categories.is_empty() || allowed_categories.contains(&d.category))
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DEV_NIC: DeviceDescriptor = DeviceDescriptor {
        id: DeviceId("net.pci-eth"),
        name: "Generic PCI Ethernet",
        category: DeviceCategory::Network,
        bus: BusKind::PCI32,
        params: &[],
    };

    const DEV_VIDEO: DeviceDescriptor = DeviceDescriptor {
        id: DeviceId("video.pci-vga"),
        name: "Generic PCI Video",
        category: DeviceCategory::Video,
        bus: BusKind::PCI32,
        params: &[],
    };

    const DEV_DISK: DeviceDescriptor = DeviceDescriptor {
        id: DeviceId("storage.ata-disk"),
        name: "Generic ATA Disk",
        category: DeviceCategory::Storage,
        bus: BusKind::IDE,
        params: &[],
    };

    #[test]
    fn catalog_rejects_duplicates_and_filters_by_bus_and_category() {
        let mut catalog = DeviceCatalog::new();
        assert!(catalog.register(&DEV_NIC));
        assert!(!catalog.register(&DEV_NIC));
        assert!(catalog.register(&DEV_VIDEO));
        assert!(catalog.register(&DEV_DISK));

        assert_eq!(catalog.len(), 3);
        assert_eq!(catalog.get("net.pci-eth"), Some(&DEV_NIC));
        assert_eq!(catalog.get("unknown"), None);

        let all_pci = catalog.compatible_for_slot(BusKind::PCI32, &[]);
        assert_eq!(all_pci.len(), 2);

        let video_pci = catalog.compatible_for_slot(BusKind::PCI32, &[DeviceCategory::Video]);
        assert_eq!(video_pci, vec![&DEV_VIDEO]);
    }
}
