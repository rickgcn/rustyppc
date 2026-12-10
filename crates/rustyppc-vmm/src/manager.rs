//! Top-level multi-VM control-plane manager ([`Vmm`]).
//!
//! Owns the [`MachineFactory`], [`DeviceCatalog`], and all live [`VmHandle`] instances with
//! zero global state, allowing concurrent multi-VM isolation in the same process.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::mpsc::Receiver;

use rustyppc_debug::trace::{TraceChannel, TraceSink};
use rustyppc_devices::audio::AudioSink;
use rustyppc_devices::storage::ata::ATA_SECTOR_SIZE;
use rustyppc_devices::storage::atapi::ATAPI_SECTOR_SIZE;
use rustyppc_devices::storage::scsi::{SCSI_CDROM_DEFAULT_SECTOR_SIZE, SCSI_DISK_SECTOR_SIZE};
use rustyppc_devices::storage::swim3::FLOPPY_SECTOR_SIZE;
use rustyppc_devices::video::DisplaySink;
use rustyppc_machine::catalog::device::{DeviceCatalog, ParamValue};
use rustyppc_machine::catalog::machine::MachineCatalog;
use rustyppc_machine::catalog::storage::{
    ATA_DISK_ID, ATAPI_CDROM_ID, FLOPPY_DRIVE_ID, SCSI_CDROM_ID, SCSI_DISK_ID,
};
use rustyppc_machine::machine::{BuildError, BuildResources, MachineFactory};
use rustyppc_machine::spec::MachineSpec;
use rustyppc_machine::validate::validate_spec;

use crate::audio::AudioChannel;
use crate::display::DisplayChannel;
use crate::error::VmmError;
use crate::handle::VmHandle;
use crate::net::switch::{SwitchConfig, SwitchId, SwitchInfo, VirtualSwitch};
use crate::protocol::{VmId, VmOptions, VmmEvent};
use crate::storage::RawFileBackend;
use crate::worker::spawn_worker;

/// Board-agnostic Hypervisor manager coordinating multiple isolated VM instances.
pub struct Vmm {
    factory: MachineFactory,
    devices: DeviceCatalog,
    vms: BTreeMap<VmId, VmHandle>,
    switches: BTreeMap<SwitchId, VirtualSwitch>,
    next_vm_id: u64,
}

impl Vmm {
    pub fn new(factory: MachineFactory, devices: DeviceCatalog) -> Self {
        Self {
            factory,
            devices,
            vms: BTreeMap::new(),
            switches: BTreeMap::new(),
            next_vm_id: 1,
        }
    }

    /// Creates and registers a named [`VirtualSwitch`] owned by this [`Vmm`] instance.
    pub fn create_switch(
        &mut self,
        id: impl Into<String>,
        config: SwitchConfig,
    ) -> Result<VirtualSwitch, VmmError> {
        let key = SwitchId(id.into());
        if key.0.trim().is_empty() {
            return Err(VmmError::Network(
                "virtual switch id cannot be empty".to_owned(),
            ));
        }
        if self.switches.contains_key(&key) {
            return Err(VmmError::Network(format!(
                "virtual switch '{}' already exists",
                key.0
            )));
        }
        let sw = VirtualSwitch::new(key.clone(), config);
        self.switches.insert(key, sw.clone());
        Ok(sw)
    }

    /// Looks up a registered [`VirtualSwitch`] by identifier.
    pub fn switch(&self, id: &str) -> Option<VirtualSwitch> {
        self.switches.get(&SwitchId(id.to_owned())).cloned()
    }

    /// Lists point-in-time summaries for every registered [`VirtualSwitch`].
    pub fn list_switches(&self) -> Vec<SwitchInfo> {
        self.switches.values().map(VirtualSwitch::info).collect()
    }

    /// Removes a [`VirtualSwitch`] once no guest ports remain attached to it.
    pub fn delete_switch(&mut self, id: &str) -> Result<(), VmmError> {
        let key = SwitchId(id.to_owned());
        let Some(sw) = self.switches.get(&key) else {
            return Err(VmmError::Network(format!(
                "virtual switch '{id}' not found"
            )));
        };
        if sw.port_count() > 0 {
            return Err(VmmError::Network(format!(
                "virtual switch '{id}' still has {} attached port(s)",
                sw.port_count()
            )));
        }
        if let Some(removed) = self.switches.remove(&key) {
            removed.shutdown();
        }
        Ok(())
    }

    pub fn machine_catalog(&self) -> &MachineCatalog {
        self.factory.catalog()
    }

    pub fn device_catalog(&self) -> &DeviceCatalog {
        &self.devices
    }

    pub fn vm_count(&self) -> usize {
        self.vms.len()
    }

    pub fn vm_ids(&self) -> Vec<VmId> {
        self.vms.keys().copied().collect()
    }

    pub fn vm(&self, id: VmId) -> Option<&VmHandle> {
        self.vms.get(&id)
    }

    /// Validates `spec`, constructs the board via [`MachineFactory`], and spawns an isolated VM worker.
    ///
    /// When `resources.display` is `None`, automatically attaches a VMM-managed
    /// [`DisplayChannel`] accessible through [`VmHandle::attach_display`]; headless callers that
    /// never attach a viewport incur zero display rasterization overhead.
    pub fn create_vm(
        &mut self,
        spec: &MachineSpec,
        mut resources: BuildResources,
        options: VmOptions,
    ) -> Result<(VmId, Receiver<VmmEvent>), VmmError> {
        validate_spec(spec, self.factory.catalog(), &self.devices)
            .map_err(BuildError::Validation)?;

        for attach in &spec.slots {
            if resources.block_backends.contains_key(&attach.slot_id) {
                continue;
            }
            let (sector_size, default_ro) = if attach.device_id == ATA_DISK_ID.0 {
                (ATA_SECTOR_SIZE as u32, false)
            } else if attach.device_id == ATAPI_CDROM_ID.0 {
                (ATAPI_SECTOR_SIZE as u32, true)
            } else if attach.device_id == SCSI_DISK_ID.0 {
                (SCSI_DISK_SECTOR_SIZE as u32, false)
            } else if attach.device_id == SCSI_CDROM_ID.0 {
                (SCSI_CDROM_DEFAULT_SECTOR_SIZE as u32, true)
            } else if attach.device_id == FLOPPY_DRIVE_ID.0 {
                (FLOPPY_SECTOR_SIZE as u32, false)
            } else {
                continue;
            };
            let Some(ParamValue::String(image_path)) = attach.params.get("image") else {
                continue;
            };
            if image_path.is_empty() {
                continue;
            }
            let read_only = match attach.params.get("read_only") {
                Some(ParamValue::Bool(flag)) => *flag,
                _ => default_ro,
            };
            let backend = RawFileBackend::open(image_path, sector_size, read_only)?;
            resources
                .block_backends
                .insert(attach.slot_id.clone(), Box::new(backend));
        }

        let display = if resources.display.is_none() {
            let channel = DisplayChannel::new();
            let sink: Arc<dyn DisplaySink> = Arc::new(channel.clone());
            resources.display = Some(sink);
            Some(channel)
        } else {
            None
        };

        let audio = if resources.audio.is_none() {
            let channel = AudioChannel::new();
            let sink: Arc<dyn AudioSink> = Arc::new(channel.clone());
            resources.audio = Some(sink);
            Some(channel)
        } else {
            None
        };

        let trace = TraceChannel::new(options.trace_capacity, options.trace_filter);
        if resources.trace.is_none() {
            let sink: Arc<dyn TraceSink> = Arc::new(trace.clone());
            resources.trace = Some(sink);
        }

        let machine = self.factory.build(spec, &self.devices, resources)?;
        let machine_id = machine.machine_id();
        let id = VmId(self.next_vm_id);
        self.next_vm_id = self.next_vm_id.checked_add(1).expect("VmId overflow");

        let (cmd_tx, event_rx, join) = spawn_worker(
            id,
            machine,
            display.clone(),
            audio.clone(),
            trace.clone(),
            options,
        );
        let handle = VmHandle::new(id, machine_id, display, audio, trace, cmd_tx, join);
        self.vms.insert(id, handle);
        Ok((id, event_rx))
    }

    /// Shuts down and removes VM `id`, joining its worker thread cleanly.
    pub fn destroy_vm(&mut self, id: VmId) -> Result<(), VmmError> {
        let mut handle = self.vms.remove(&id).ok_or(VmmError::VmNotFound(id.0))?;
        handle.shutdown();
        Ok(())
    }
}

impl Drop for Vmm {
    fn drop(&mut self) {
        self.vms.clear();
        for sw in self.switches.values() {
            sw.shutdown();
        }
    }
}
