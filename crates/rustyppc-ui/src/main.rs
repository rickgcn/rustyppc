//! `RustyPPC` native desktop VM Manager binary.

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod shell;

use std::process::ExitCode;

fn main() -> ExitCode {
    shell::run()
}
