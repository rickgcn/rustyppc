//! Contiguous bump-pointer RWX executable memory provider for Cranelift `JITModule`.
//!
//! Avoids per-block `VirtualAlloc` / `VirtualProtect` / `FlushProcessWriteBuffers` syscalls and
//! packs dozens of compiled basic blocks per 4 KiB host page to preserve host CPU `iTLB` density.

use std::io;

use cranelift_jit::{BranchProtection, JITMemoryKind, JITMemoryProvider};
use cranelift_module::ModuleResult;

/// Default contiguous JIT code buffer size per VM core (64 MiB).
pub const DEFAULT_CODE_ARENA_BYTES: usize = 64 * 1024 * 1024;

#[cfg(windows)]
mod os {
    use core::ffi::c_void;
    use std::io;

    const MEM_COMMIT: u32 = 0x1000;
    const MEM_RESERVE: u32 = 0x2000;
    const MEM_RELEASE: u32 = 0x8000;
    const PAGE_EXECUTE_READWRITE: u32 = 0x40;

    unsafe extern "system" {
        fn VirtualAlloc(
            lp_address: *mut c_void,
            dw_size: usize,
            fl_allocation_type: u32,
            fl_protect: u32,
        ) -> *mut c_void;
        fn VirtualFree(lp_address: *mut c_void, dw_size: usize, dw_free_type: u32) -> i32;
        #[cfg(target_arch = "aarch64")]
        fn GetCurrentProcess() -> *mut c_void;
        #[cfg(target_arch = "aarch64")]
        fn FlushInstructionCache(
            h_process: *mut c_void,
            lp_base_address: *const c_void,
            dw_size: usize,
        ) -> i32;
    }

    pub fn alloc_rwx(size: usize) -> io::Result<*mut u8> {
        // SAFETY: `VirtualAlloc` with null address reserves and commits `size` fresh RWX bytes.
        let ptr = unsafe {
            VirtualAlloc(
                core::ptr::null_mut(),
                size,
                MEM_COMMIT | MEM_RESERVE,
                PAGE_EXECUTE_READWRITE,
            )
        };
        if ptr.is_null() {
            return Err(io::Error::last_os_error());
        }
        Ok(ptr.cast::<u8>())
    }

    pub unsafe fn free_rwx(ptr: *mut u8, _size: usize) {
        if !ptr.is_null() {
            // SAFETY: Caller guarantees `ptr` came from `alloc_rwx` and no code inside it is active.
            let _ = unsafe { VirtualFree(ptr.cast::<c_void>(), 0, MEM_RELEASE) };
        }
    }

    #[inline(always)]
    pub unsafe fn sync_icache(_ptr: *const u8, _len: usize) {
        #[cfg(target_arch = "aarch64")]
        if _len > 0 {
            // SAFETY: `ptr..ptr+len` is a valid committed executable range in the current process.
            unsafe {
                let proc = GetCurrentProcess();
                let _ = FlushInstructionCache(proc, _ptr.cast::<c_void>(), _len);
            }
        }
    }
}

#[cfg(unix)]
mod os {
    use core::ffi::c_void;
    use std::io;

    const PROT_READ: i32 = 0x1;
    const PROT_WRITE: i32 = 0x2;
    const PROT_EXEC: i32 = 0x4;
    const MAP_PRIVATE: i32 = 0x02;
    #[cfg(target_os = "macos")]
    const MAP_ANON: i32 = 0x1000;
    #[cfg(not(target_os = "macos"))]
    const MAP_ANON: i32 = 0x20;
    const MAP_FAILED: *mut c_void = !0usize as *mut c_void;

    unsafe extern "C" {
        fn mmap(
            addr: *mut c_void,
            length: usize,
            prot: i32,
            flags: i32,
            fd: i32,
            offset: isize,
        ) -> *mut c_void;
        fn munmap(addr: *mut c_void, length: usize) -> i32;
    }

    pub fn alloc_rwx(size: usize) -> io::Result<*mut u8> {
        // SAFETY: Anonymous private RWX mapping of `size` bytes.
        let ptr = unsafe {
            mmap(
                core::ptr::null_mut(),
                size,
                PROT_READ | PROT_WRITE | PROT_EXEC,
                MAP_PRIVATE | MAP_ANON,
                -1,
                0,
            )
        };
        if ptr == MAP_FAILED || ptr.is_null() {
            return Err(io::Error::last_os_error());
        }
        Ok(ptr.cast::<u8>())
    }

    pub unsafe fn free_rwx(ptr: *mut u8, size: usize) {
        if !ptr.is_null() {
            // SAFETY: Caller guarantees `ptr`/`size` came from `alloc_rwx` and no code is active.
            let _ = unsafe { munmap(ptr.cast::<c_void>(), size) };
        }
    }

    #[inline(always)]
    pub unsafe fn sync_icache(_ptr: *const u8, _len: usize) {
        #[cfg(target_arch = "aarch64")]
        if _len > 0 {
            unsafe extern "C" {
                fn __clear_cache(start: *mut u8, end: *mut u8);
            }
            // SAFETY: `_ptr.._ptr+_len` is a valid RWX mapping in the current process.
            unsafe {
                __clear_cache(_ptr.cast_mut(), _ptr.add(_len).cast_mut());
            }
        }
    }
}

/// Contiguous single-region RWX bump allocator for Cranelift JIT code and rodata.
pub struct BumpCodeArena {
    base: *mut u8,
    capacity: usize,
    offset: usize,
    last_synced: usize,
}

// SAFETY: `BumpCodeArena` exclusively owns its OS memory mapping and is accessed only on the
// single VM worker thread holding `&mut BlockCache`.
unsafe impl Send for BumpCodeArena {}

impl BumpCodeArena {
    /// Reserves and commits a contiguous `capacity`-byte RWX code buffer.
    pub fn new(capacity: usize) -> io::Result<Self> {
        let base = os::alloc_rwx(capacity)?;
        Ok(Self {
            base,
            capacity,
            offset: 0,
            last_synced: 0,
        })
    }
}

impl JITMemoryProvider for BumpCodeArena {
    fn allocate(&mut self, size: usize, align: u64, _kind: JITMemoryKind) -> io::Result<*mut u8> {
        if self.base.is_null() {
            return Err(io::Error::new(
                io::ErrorKind::OutOfMemory,
                "JIT code arena freed",
            ));
        }
        let align = usize::try_from(align).unwrap_or(16).max(16);
        debug_assert!(align.is_power_of_two());
        let aligned = (self.offset + (align - 1)) & !(align - 1);
        let end = aligned
            .checked_add(size)
            .ok_or_else(|| io::Error::new(io::ErrorKind::OutOfMemory, "JIT code arena overflow"))?;
        if end > self.capacity {
            return Err(io::Error::new(
                io::ErrorKind::OutOfMemory,
                "JIT code arena exhausted",
            ));
        }
        self.offset = end;
        // SAFETY: `aligned < end <= self.capacity` within the committed mapping at `self.base`.
        Ok(unsafe { self.base.add(aligned) })
    }

    unsafe fn free_memory(&mut self) {
        let ptr = core::mem::replace(&mut self.base, core::ptr::null_mut());
        let cap = self.capacity;
        self.capacity = 0;
        self.offset = 0;
        self.last_synced = 0;
        // SAFETY: Caller (`JITModule::free_memory`) guarantees no JIT code in this arena is live.
        unsafe {
            os::free_rwx(ptr, cap);
        }
    }

    fn finalize(&mut self, _branch_protection: BranchProtection) -> ModuleResult<()> {
        if self.offset > self.last_synced && !self.base.is_null() {
            let start = self.last_synced;
            let len = self.offset - start;
            self.last_synced = self.offset;
            // SAFETY: `start..start+len` lies within `[self.base, self.base + self.capacity)`.
            unsafe {
                os::sync_icache(self.base.add(start), len);
            }
        }
        Ok(())
    }
}

impl Drop for BumpCodeArena {
    fn drop(&mut self) {
        if !self.base.is_null() {
            // SAFETY: `BumpCodeArena` is dropped only after `JITModule` drops or frees memory.
            unsafe {
                self.free_memory();
            }
        }
    }
}
