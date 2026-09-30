// Copyright (c) 2026 vivo Mobile Communication Co., Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//       http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Integration test for `/dev/dma_controller`: drives the M2M memcpy ioctl
//! end-to-end through the VFS syscall surface (`open` / `ioctl` / `close`),
//! the same path a userspace app would take.
//!
//! Gated on `dma_controller` (selected by `SOC_ESP32C6` today) plus
//! `enable_vfs` — the test drives the device through the VFS syscall surface
//! (`open`/`ioctl`/`close`), so both must be on. The test logic itself names no
//! SoC symbol and is portable to any future board that selects
//! `CONFIG_DMA_CONTROLLER` and registers a `dma0` singleton.
//!
//! Buffers come from `posix_memalign` (→ `blueos::allocator` → physical SRAM
//! on ESP32-C6's no-MMU memory model), which is what makes the device's
//! userspace-pointer deref sound here.

use blueos::ffi::{free, posix_memalign};
use blueos::vfs::syscalls::{close, ioctl, open};
use blueos_test_macro::test;
use core::ffi::{c_char, c_int, c_ulong, c_void};
use semihosting::println;

// ─────────────────────────────────────────────────────────────────
//  ABI mirror of `devices/dma_controller.rs`.
//
//  `devices` is `pub(crate)`, so the integration-test crate (a separate
//  binary depending on the `blueos` rlib) cannot import these from the
//  device module. They are redeclared here instead. This mirrors the
//  flash device's convention (`drivers/flash/esp32_flash.rs` keeps its
//  own `pub const ESP32_FLASH_*` + private `#[repr(C)]` request structs
//  in the device file — no shared ioctl-ABI module exists in-tree).
//
//  ⚠ KEEP IN SYNC with `kernel/kernel/src/devices/dma_controller.rs`:
//  the command number and the field order/types/layout of `M2mUserReq`
//  must match exactly, or the ioctl will read garbage / the device will
//  reject it. `#[repr(C)]` pins the layout on both sides.
// ─────────────────────────────────────────────────────────────────

/// ioctl command: run one DMA M2M copy. Mirror of the device's `CMD_MEMCPY`.
const CMD_MEMCPY: u32 = 0x1002;

/// Caller-supplied M2M transfer descriptor, passed via `ioctl(CMD_MEMCPY)`
/// `arg`. Mirror of the device's `M2mUserReq`.
#[repr(C)]
struct M2mUserReq {
    src: usize,
    dst: usize,
    len: usize,
}

/// Open `/dev/dma_controller` with O_RDWR. Returns the fd or panics with a
/// diagnostic.
fn open_dma() -> c_int {
    let path = c"/dev/dma_controller";
    let fd = open(path.as_ptr() as *const c_char, libc::O_RDWR, 0);
    assert!(
        fd >= 0,
        "[DMA Test] failed to open /dev/dma_controller (fd={})",
        fd
    );
    fd
}

/// Allocate `size` bytes at `align` via `posix_memalign`. Panics on failure.
/// The returned raw pointer is a physical SRAM address on ESP32-C6 (no MMU),
/// which is what the DMA engine consumes directly.
unsafe fn alloc_aligned(align: usize, size: usize) -> *mut u8 {
    let mut ptr: *mut u8 = core::ptr::null_mut();
    let rc = posix_memalign(&mut ptr as *mut *mut u8, align, size);
    assert_eq!(
        rc, 0,
        "[DMA Test] posix_memalign failed (rc={})",
        rc
    );
    assert!(!ptr.is_null(), "[DMA Test] posix_memalign returned null");
    ptr
}

/// Run one M2M copy through the device and assert the destination matches
/// the source byte-for-byte.
fn run_one_copy(len: usize) {
    assert!(len > 0 && len <= 0xfff, "[DMA Test] len out of range: {}", len);

    let fd = open_dma();

    // 4-byte alignment: the GDMA outlink/inlink are happy with word-aligned
    // SRAM; posix_memalign guarantees it. Buffers are `len` bytes each.
    let align = 4;
    let src = unsafe { alloc_aligned(align, len) };
    let dst = unsafe { alloc_aligned(align, len) };

    // Fill src with a recognizable, position-dependent pattern; poison dst so
    // a no-op transfer (engine didn't move anything) is caught.
    unsafe {
        for i in 0..len {
            *src.add(i) = (i & 0xff) as u8;
            *dst.add(i) = 0xaau8;
        }
    }

    let req = M2mUserReq {
        src: src as usize,
        dst: dst as usize,
        len,
    };
    println!(
        "[DMA Test] CMD_MEMCPY: src=0x{:08x} dst=0x{:08x} len={}",
        req.src, req.dst, req.len
    );

    let rc = ioctl(
        fd,
        CMD_MEMCPY as c_ulong,
        &req as *const M2mUserReq as *mut c_void,
    );
    assert_eq!(
        rc, 0,
        "[DMA Test] ioctl(CMD_MEMCPY) failed rc={}",
        rc
    );

    // Verify the DMA actually moved the bytes.
    let mut mismatch = 0usize;
    unsafe {
        for i in 0..len {
            if *dst.add(i) != *src.add(i) {
                mismatch += 1;
                if mismatch <= 4 {
                    println!(
                        "[DMA Test] mismatch @ {}: dst=0x{:02x} src=0x{:02x}",
                        i,
                        *dst.add(i),
                        *src.add(i)
                    );
                }
            }
        }
    }
    assert_eq!(
        mismatch, 0,
        "[DMA Test] {} byte(s) differ after DMA copy",
        mismatch
    );
    println!("[DMA Test] OK: {} bytes copied & verified", len);

    unsafe {
        free(src);
        free(dst);
    }
    close(fd);
}

#[test]
fn test_dma_memcpy() {
    // A few sizes spanning sub-word, word, and multi-word — all under the
    // device's 0xfff cap (mirrors the GDMA descriptor 12-bit size field).
    run_one_copy(16);
    run_one_copy(64);
    run_one_copy(256);
    run_one_copy(1024);
    // Odd length exercises the non-word tail.
    run_one_copy(7);
}
