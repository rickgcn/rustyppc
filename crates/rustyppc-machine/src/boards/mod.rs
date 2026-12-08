//! Concrete PowerPC Macintosh machine board implementations and registration helpers.

pub mod gossamer;

use crate::machine::MachineFactory;

/// Registers all built-in machine board builders into `factory`.
pub fn register_default_boards(factory: &mut MachineFactory) {
    let _ = factory.register(Box::new(gossamer::GossamerBuilder));
}
