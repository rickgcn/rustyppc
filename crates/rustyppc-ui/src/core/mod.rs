//! Platform-agnostic, toolkit-free VM Manager core (models, runtime, forms, and controllers).
//!
//! This module contains zero `unsafe` code and never imports any OS windowing or UI toolkit.

pub mod audio;
pub mod controller;
pub mod display;
pub mod dock;
pub mod forms;
pub mod keymap;
pub mod runtime;
pub mod store;
