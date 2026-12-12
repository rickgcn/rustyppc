//! Native Windows COM Common Item Dialogs (`IFileOpenDialog` / `IFileSaveDialog`).

use std::path::{Path, PathBuf};

use windows::Win32::Foundation::HWND;
use windows::Win32::System::Com::{CLSCTX_INPROC_SERVER, CoCreateInstance, CoTaskMemFree};
use windows::Win32::UI::Shell::Common::COMDLG_FILTERSPEC;
use windows::Win32::UI::Shell::{
    FOS_FILEMUSTEXIST, FOS_FORCEFILESYSTEM, FOS_OVERWRITEPROMPT, FOS_PATHMUSTEXIST,
    FOS_PICKFOLDERS, FileOpenDialog, FileSaveDialog, IFileDialog, IFileOpenDialog, IFileSaveDialog,
    IShellItem, SHCreateItemFromParsingName, SIGDN_FILESYSPATH,
};
use windows::core::PCWSTR;

use crate::shell::win32::menu::to_wide;

/// Opens a native Windows File Open dialog owned by `owner`.
pub fn pick_open_file(
    owner: HWND,
    title: &str,
    initial_dir: Option<&Path>,
    filter_name: &str,
    extensions: &[&str],
) -> Option<PathBuf> {
    // SAFETY: COM is initialized on the UI thread in `win32::run`.
    unsafe {
        let dialog: IFileOpenDialog =
            CoCreateInstance(&FileOpenDialog, None, CLSCTX_INPROC_SERVER).ok()?;
        configure_dialog(
            &dialog.clone().into(),
            title,
            initial_dir,
            filter_name,
            extensions,
            FOS_FORCEFILESYSTEM | FOS_FILEMUSTEXIST | FOS_PATHMUSTEXIST,
        );
        dialog.Show(Some(owner)).ok()?;
        let item = dialog.GetResult().ok()?;
        shell_item_path(&item)
    }
}

/// Opens a native Windows Folder Picker dialog (`FOS_PICKFOLDERS`) owned by `owner`.
pub fn pick_folder(owner: HWND, title: &str, initial_dir: Option<&Path>) -> Option<PathBuf> {
    // SAFETY: COM is initialized on the UI thread in `win32::run`.
    unsafe {
        let dialog: IFileOpenDialog =
            CoCreateInstance(&FileOpenDialog, None, CLSCTX_INPROC_SERVER).ok()?;
        let base: IFileDialog = dialog.clone().into();
        let title_w = to_wide(title);
        let _ = base.SetTitle(PCWSTR(title_w.as_ptr()));
        if let Ok(opts) = base.GetOptions() {
            let _ =
                base.SetOptions(opts | FOS_PICKFOLDERS | FOS_FORCEFILESYSTEM | FOS_PATHMUSTEXIST);
        }
        if let Some(dir) = initial_dir
            && dir.is_dir()
        {
            let dir_w = to_wide(&dir.display().to_string());
            if let Ok(folder) =
                SHCreateItemFromParsingName::<_, _, IShellItem>(PCWSTR(dir_w.as_ptr()), None)
            {
                let _ = base.SetFolder(&folder);
            }
        }
        dialog.Show(Some(owner)).ok()?;
        let item = dialog.GetResult().ok()?;
        shell_item_path(&item)
    }
}

/// Opens a native Windows File Save dialog owned by `owner`.
pub fn pick_save_file(
    owner: HWND,
    title: &str,
    default_name: &str,
    filter_name: &str,
    extensions: &[&str],
) -> Option<PathBuf> {
    // SAFETY: COM is initialized on the UI thread in `win32::run`.
    unsafe {
        let dialog: IFileSaveDialog =
            CoCreateInstance(&FileSaveDialog, None, CLSCTX_INPROC_SERVER).ok()?;
        let base: IFileDialog = dialog.clone().into();
        configure_dialog(
            &base,
            title,
            None,
            filter_name,
            extensions,
            FOS_FORCEFILESYSTEM | FOS_OVERWRITEPROMPT | FOS_PATHMUSTEXIST,
        );
        if !default_name.is_empty() {
            let name_w = to_wide(default_name);
            let _ = dialog.SetFileName(PCWSTR(name_w.as_ptr()));
        }
        if let Some(first_ext) = extensions.first() {
            let ext_w = to_wide(first_ext.trim_start_matches('.'));
            let _ = dialog.SetDefaultExtension(PCWSTR(ext_w.as_ptr()));
        }
        dialog.Show(Some(owner)).ok()?;
        let item = dialog.GetResult().ok()?;
        shell_item_path(&item)
    }
}

unsafe fn configure_dialog(
    dialog: &IFileDialog,
    title: &str,
    initial_dir: Option<&Path>,
    filter_name: &str,
    extensions: &[&str],
    extra_options: windows::Win32::UI::Shell::FILEOPENDIALOGOPTIONS,
) {
    // SAFETY: Caller guarantees `dialog` is a valid COM object on the UI thread.
    unsafe {
        let title_w = to_wide(title);
        let _ = dialog.SetTitle(PCWSTR(title_w.as_ptr()));

        if let Ok(opts) = dialog.GetOptions() {
            let _ = dialog.SetOptions(opts | extra_options);
        }

        if let Some(dir) = initial_dir
            && dir.is_dir()
        {
            let dir_w = to_wide(&dir.display().to_string());
            if let Ok(folder) =
                SHCreateItemFromParsingName::<_, _, IShellItem>(PCWSTR(dir_w.as_ptr()), None)
            {
                let _ = dialog.SetFolder(&folder);
            }
        }

        let spec_pattern = if extensions.is_empty() {
            "*.*".to_owned()
        } else {
            extensions
                .iter()
                .map(|e| format!("*.{}", e.trim_start_matches('.')))
                .collect::<Vec<_>>()
                .join(";")
        };
        let label_full = format!("{filter_name} ({spec_pattern})");
        let label_w = to_wide(&label_full);
        let pat_w = to_wide(&spec_pattern);
        let all_label_w = to_wide("All Files (*.*)");
        let all_pat_w = to_wide("*.*");

        let filters = if extensions.is_empty() {
            vec![COMDLG_FILTERSPEC {
                pszName: PCWSTR(all_label_w.as_ptr()),
                pszSpec: PCWSTR(all_pat_w.as_ptr()),
            }]
        } else {
            vec![
                COMDLG_FILTERSPEC {
                    pszName: PCWSTR(label_w.as_ptr()),
                    pszSpec: PCWSTR(pat_w.as_ptr()),
                },
                COMDLG_FILTERSPEC {
                    pszName: PCWSTR(all_label_w.as_ptr()),
                    pszSpec: PCWSTR(all_pat_w.as_ptr()),
                },
            ]
        };
        let _ = dialog.SetFileTypes(&filters);
    }
}

unsafe fn shell_item_path(item: &IShellItem) -> Option<PathBuf> {
    // SAFETY: `GetDisplayName` allocates a CoTaskMem UTF-16 string freed via `CoTaskMemFree`.
    unsafe {
        let pwstr = item.GetDisplayName(SIGDN_FILESYSPATH).ok()?;
        let s = pwstr.to_string().ok();
        CoTaskMemFree(Some(pwstr.0.cast()));
        s.map(PathBuf::from)
    }
}
