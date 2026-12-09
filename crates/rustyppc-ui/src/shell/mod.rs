//! Platform-native OS shells over [`rustyppc_ui::core::controller::AppController`].

#[cfg(target_os = "windows")]
mod win32;

use std::process::ExitCode;

/// Runs the active platform's native desktop shell.
pub fn run() -> ExitCode {
    #[cfg(target_os = "windows")]
    {
        win32::run()
    }
    #[cfg(not(target_os = "windows"))]
    {
        eprintln!("Native desktop shell is currently implemented for Windows (Win32 + Direct2D).");
        ExitCode::FAILURE
    }
}
