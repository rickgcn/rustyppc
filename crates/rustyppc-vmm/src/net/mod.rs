//! Hypervisor virtual switching fabric and Layer 2 capture support.
//!
//! Each [`crate::manager::Vmm`] instance owns an independent registry of named
//! [`switch::VirtualSwitch`] instances with zero global state. Guest NICs attach via
//! [`switch::SwitchPort`] (implementing [`rustyppc_devices::net::NetBackend`]) so multiple
//! concurrent VMs communicate at Layer 2 (including Ethernet unicast, broadcast, and
//! AppleTalk/EtherTalk multicast) and optionally bridge through a pluggable [`switch::SwitchUplink`].

pub mod nat;
pub mod nfs;
pub mod pcap;
pub mod switch;
pub mod tftp;
