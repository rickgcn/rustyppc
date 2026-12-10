//! Built-in display controller descriptors for onboard and pluggable video hardware.

use rustyppc_devices::video::monitor::MonitorPreset;

use crate::catalog::device::{
    BusKind, DeviceCategory, DeviceDescriptor, DeviceId, ParamDefault, ParamKind, ParamSpec,
};

/// Stable slot identifier for a board's integrated video controller.
pub const ONBOARD_VIDEO_SLOT: &str = "onboard-video";

/// Stable device identifier for the Apple Gossamer onboard ATI 3D RAGE PRO controller.
pub const ATI_RAGE_PRO_ID: DeviceId = DeviceId("video.ati-rage-pro");

/// Allowed SGRAM sizes (in MiB) for the onboard ATI 3D RAGE PRO (`G3DEVNOTE §1`).
pub const ATI_RAGE_PRO_VRAM_VALUES: [&str; 3] = ["2", "4", "6"];

const ATI_RAGE_PRO_PARAMS: [ParamSpec; 2] = [
    ParamSpec {
        key: "vram_mib",
        label: "Video Memory (MiB)",
        kind: ParamKind::Enum(&ATI_RAGE_PRO_VRAM_VALUES),
        required: false,
        default: Some(ParamDefault::Str("6")),
    },
    ParamSpec {
        key: "monitor",
        label: "Monitor",
        kind: ParamKind::Enum(&MonitorPreset::ALL_IDS),
        required: false,
        default: Some(ParamDefault::Str("ddc-multisync")),
    },
];

/// Declarative descriptor for the onboard ATI 3D RAGE PRO display controller.
pub const ATI_RAGE_PRO_DESCRIPTOR: DeviceDescriptor = DeviceDescriptor {
    id: ATI_RAGE_PRO_ID,
    name: "ATI 3D RAGE PRO",
    category: DeviceCategory::Video,
    bus: BusKind::ONBOARD,
    params: &ATI_RAGE_PRO_PARAMS,
};
