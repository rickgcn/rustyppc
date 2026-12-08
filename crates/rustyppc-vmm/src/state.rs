//! Pure VM lifecycle state machine enforcing deterministic control-plane transitions.

use std::fmt;

use crate::error::VmmError;

/// Explicit lifecycle state of a managed virtual machine instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum VmState {
    Stopped,
    Running,
    Paused,
    Saving { was_running: bool },
    Restoring,
    Faulted,
}

impl fmt::Display for VmState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Stopped => f.write_str("Stopped"),
            Self::Running => f.write_str("Running"),
            Self::Paused => f.write_str("Paused"),
            Self::Saving { .. } => f.write_str("Saving"),
            Self::Restoring => f.write_str("Restoring"),
            Self::Faulted => f.write_str("Faulted"),
        }
    }
}

impl VmState {
    fn invalid(self, action: &'static str) -> VmmError {
        VmmError::InvalidTransition { from: self, action }
    }

    pub fn on_start(self) -> Result<Self, VmmError> {
        match self {
            Self::Stopped => Ok(Self::Running),
            _ => Err(self.invalid("start")),
        }
    }

    pub fn on_pause(self) -> Result<Self, VmmError> {
        match self {
            Self::Running => Ok(Self::Paused),
            _ => Err(self.invalid("pause")),
        }
    }

    pub fn on_resume(self) -> Result<Self, VmmError> {
        match self {
            Self::Paused => Ok(Self::Running),
            _ => Err(self.invalid("resume")),
        }
    }

    pub fn on_step(self) -> Result<Self, VmmError> {
        match self {
            Self::Paused => Ok(Self::Paused),
            _ => Err(self.invalid("step")),
        }
    }

    pub fn begin_save(self) -> Result<Self, VmmError> {
        match self {
            Self::Running => Ok(Self::Saving { was_running: true }),
            Self::Paused => Ok(Self::Saving { was_running: false }),
            _ => Err(self.invalid("save_snapshot")),
        }
    }

    pub fn finish_save(self) -> Result<Self, VmmError> {
        match self {
            Self::Saving { was_running: true } => Ok(Self::Running),
            Self::Saving { was_running: false } => Ok(Self::Paused),
            _ => Err(self.invalid("finish_save")),
        }
    }

    pub fn begin_restore(self) -> Result<Self, VmmError> {
        match self {
            Self::Stopped | Self::Paused => Ok(Self::Restoring),
            _ => Err(self.invalid("restore_snapshot")),
        }
    }

    pub fn finish_restore(self) -> Result<Self, VmmError> {
        match self {
            Self::Restoring => Ok(Self::Paused),
            _ => Err(self.invalid("finish_restore")),
        }
    }

    pub fn on_power_off(self) -> Result<Self, VmmError> {
        match self {
            Self::Running | Self::Paused | Self::Faulted => Ok(Self::Stopped),
            _ => Err(self.invalid("power_off")),
        }
    }

    /// Validates a reset transition.
    ///
    /// Hard reset is accepted from `Stopped`, `Running`, `Paused`, and `Faulted` (recovering
    /// `Faulted` back into `Paused` for inspection); soft reset (`SRESET`) requires `Running` or
    /// `Paused`.
    pub fn on_reset(self, hard: bool) -> Result<Self, VmmError> {
        if hard {
            match self {
                Self::Stopped => Ok(Self::Stopped),
                Self::Running => Ok(Self::Running),
                Self::Paused | Self::Faulted => Ok(Self::Paused),
                Self::Saving { .. } | Self::Restoring => Err(self.invalid("hard_reset")),
            }
        } else {
            match self {
                Self::Running => Ok(Self::Running),
                Self::Paused => Ok(Self::Paused),
                _ => Err(self.invalid("soft_reset")),
            }
        }
    }

    pub fn on_fault(self) -> Result<Self, VmmError> {
        match self {
            Self::Running | Self::Paused => Ok(Self::Faulted),
            _ => Err(self.invalid("fault")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn valid_lifecycle_paths_succeed() {
        let s = VmState::Stopped.on_start().unwrap();
        assert_eq!(s, VmState::Running);

        // Save while running returns to Running.
        let s = s.begin_save().unwrap();
        assert_eq!(s, VmState::Saving { was_running: true });
        let s = s.finish_save().unwrap();
        assert_eq!(s, VmState::Running);

        // Pause -> step -> save while paused -> restore -> resume.
        let s = s.on_pause().unwrap();
        assert_eq!(s, VmState::Paused);
        assert_eq!(s.on_step().unwrap(), VmState::Paused);

        let s = s.begin_save().unwrap().finish_save().unwrap();
        assert_eq!(s, VmState::Paused);

        let s = s.begin_restore().unwrap();
        assert_eq!(s, VmState::Restoring);
        let s = s.finish_restore().unwrap();
        assert_eq!(s, VmState::Paused);

        // Fault recovery via hard reset -> Paused, or power off -> Stopped.
        let f = s.on_resume().unwrap().on_fault().unwrap();
        assert_eq!(f, VmState::Faulted);
        assert_eq!(f.on_reset(true).unwrap(), VmState::Paused);
        assert_eq!(f.on_power_off().unwrap(), VmState::Stopped);
    }

    #[test]
    fn illegal_transitions_return_structured_error() {
        assert!(matches!(
            VmState::Running.begin_restore(),
            Err(VmmError::InvalidTransition {
                from: VmState::Running,
                action: "restore_snapshot",
            })
        ));
        assert!(VmState::Stopped.on_pause().is_err());
        assert!(VmState::Stopped.on_resume().is_err());
        assert!(VmState::Stopped.on_step().is_err());
        assert!(VmState::Stopped.begin_save().is_err());
        assert!(VmState::Stopped.on_power_off().is_err());
        assert!(VmState::Stopped.on_reset(false).is_err());
        assert!(VmState::Running.on_step().is_err());
        assert!(VmState::Faulted.on_resume().is_err());
        assert!(VmState::Faulted.on_reset(false).is_err());
        assert!(VmState::Faulted.begin_save().is_err());
    }
}
