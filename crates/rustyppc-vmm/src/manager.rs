//! Top-level multi-VM control-plane manager ([`Vmm`]).
//!
//! Owns the [`MachineFactory`], [`DeviceCatalog`], and all live [`VmHandle`] instances with
//! zero global state, allowing concurrent multi-VM isolation in the same process.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::mpsc::Receiver;

use rustyppc_debug::trace::{TraceChannel, TraceSink};
use rustyppc_devices::video::DisplaySink;
use rustyppc_machine::catalog::device::DeviceCatalog;
use rustyppc_machine::catalog::machine::MachineCatalog;
use rustyppc_machine::machine::{BuildResources, MachineFactory};
use rustyppc_machine::spec::MachineSpec;

use crate::display::DisplayChannel;
use crate::error::VmmError;
use crate::handle::VmHandle;
use crate::protocol::{VmId, VmOptions, VmmEvent};
use crate::worker::spawn_worker;

/// Board-agnostic Hypervisor manager coordinating multiple isolated VM instances.
pub struct Vmm {
    factory: MachineFactory,
    devices: DeviceCatalog,
    vms: BTreeMap<VmId, VmHandle>,
    next_vm_id: u64,
}

impl Vmm {
    pub fn new(factory: MachineFactory, devices: DeviceCatalog) -> Self {
        Self {
            factory,
            devices,
            vms: BTreeMap::new(),
            next_vm_id: 1,
        }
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
        let display = if resources.display.is_none() {
            let channel = DisplayChannel::new();
            let sink: Arc<dyn DisplaySink> = Arc::new(channel.clone());
            resources.display = Some(sink);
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

        let (cmd_tx, event_rx, join) =
            spawn_worker(id, machine, display.clone(), trace.clone(), options);
        let handle = VmHandle::new(id, machine_id, display, trace, cmd_tx, join);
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
