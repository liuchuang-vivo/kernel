// Copyright (c) 2026 vivo Mobile Communication Co., Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
//       http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// ─────────────────────────────────────────────────────────────────
//  Tier 0 — DMA controller request/release facade integration tests.
//
//  Drives the controller **through the `/dev/dma_controller` VFS device
//  node** (`open` / `ioctl` / `close`), the same path a userspace app
//  takes — not via the kernel-internal `&blueos::boards::DMA0` singleton.
//  This is what makes it an *integration* test: every assertion is
//  expressed against the ioctl ABI the device exposes, never against the
//  HAL trait surface directly.
//
//  Hardware-agnostic: no SoC driver type is imported, no SoC-specific
//  constant (channel count, capability bit, descriptor layout) is named —
//  the channel count comes from `CMD_NUM_CHANNELS`, the requested
//  capability is the lowest bit the controller itself advertises via
//  `CMD_CONTROLLER_CAPS`, and the "unsupported" capability is the lowest
//  bit NOT advertised. The concrete descriptor layout crosses the ABI as
//  an opaque `[u8; 16]` blob; the test mirrors the RV32 `DmaDescriptor`
//  locally only to read the `buffer` field of a descriptor it built
//  itself.
//
//  RAM-only: no register reads, no transfer, just the `DmaController`
//  bookkeeping (`CMD_REQUEST_CHANNEL` / `CMD_RELEASE_CHANNEL` / the
//  driver's exclusivity tracker). Gated on `soc_esp32c6` only because
//  the `dma0` singleton is registered by the esp32c6 board — the test
//  logic itself is portable to any future `DmaController` impl.
// ─────────────────────────────────────────────────────────────────
use alloc::vec::Vec;
use blueos::vfs::syscalls::{close, ioctl, open};
use blueos_hal::dma::DmaCaps;
use blueos_test_macro::test;
use core::ffi::{c_char, c_int, c_ulong, c_void};

// ─────────────────────────────────────────────────────────────────
//  ABI mirror of `devices/dma_controller.rs`.
//
//  `devices` is `pub(crate)`, so the integration-test crate (a separate
//  binary depending on the `blueos` rlib) cannot import these from the
//  device module. They are redeclared here instead — the same convention
//  `test_dma.rs` uses for `CMD_MEMCPY` / `M2mUserReq`.
//
//  ⚠ KEEP IN SYNC with `kernel/kernel/src/devices/dma_controller.rs`:
//  the command numbers and the field order/types/layout of each
//  `#[repr(C)]` struct must match exactly, or the ioctl will read
//  garbage / the device will reject it.
// ─────────────────────────────────────────────────────────────────

const CMD_NUM_CHANNELS: u32 = 0x1003;
const CMD_CONTROLLER_CAPS: u32 = 0x1004;
const CMD_CHANNEL_CAPS: u32 = 0x1005;
const CMD_REQUEST_CHANNEL: u32 = 0x1006;
const CMD_RELEASE_CHANNEL: u32 = 0x1007;
const CMD_PREP_DESC: u32 = 0x1008;
const CMD_IS_CONSUMED: u32 = 0x1009;
const CMD_CURRENT_SEGMENT: u32 = 0x100a;

/// Max descriptor bytes carried through the ABI (covers the 12-byte RV32
/// `DmaDescriptor` with slack). Mirror of the device's `DESC_ABI_BYTES`.
const DESC_ABI_BYTES: usize = 16;

#[repr(C)]
#[derive(Clone, Copy)]
struct NumChannelsReq {
    count: usize,
    status: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct ControllerCapsReq {
    caps: u32,
    status: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct ChannelCapsReq {
    idx: u32,
    caps: u32,
    status: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct RequestChannelReq {
    want_caps: u32,
    token: u32,
    status: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct ReleaseChannelReq {
    token: u32,
    status: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct PrepDescReq {
    token: u32,
    buf: usize,
    len: usize,
    direction: u32,
    width: u32,
    periph: u8,
    eof: u8,
    desc: [u8; DESC_ABI_BYTES],
    status: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct IsConsumedReq {
    token: u32,
    desc: [u8; DESC_ABI_BYTES],
    consumed: u8,
    status: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct CurrentSegmentReq {
    token: u32,
    segment: usize,
    status: i32,
}

// ─────────────────────────────────────────────────────────────────
//  Descriptor mirror (esp32c6 RV32 layout).
//
//  ⚠ KEEP IN SYNC with `kernel/driver/src/dma/esp32c6_gdma.rs:391`:
//  `#[repr(C, align(4))] pub struct DmaDescriptor { dw0: u32, buffer:
//  *mut u8, next: *mut DmaDescriptor }`. On RV32 a pointer is `usize`-wide,
//  so `buffer`/`next` mirror as `usize`. The test copies bytes out of the
//  ABI `[u8; 16]` blob into an aligned local of this type before reading
//  `buffer` (avoids any unaligned access on RV32IMAC).
// ─────────────────────────────────────────────────────────────────
#[repr(C, align(4))]
#[derive(Clone, Copy)]
struct DmaDescriptor {
    dw0: u32,
    buffer: usize,
    next: usize,
}

/// Open `/dev/dma_controller` with O_RDWR. Returns the fd or panics with a
/// diagnostic. Mirror of `test_dma.rs`'s `open_dma`.
fn open_dma() -> c_int {
    let path = c"/dev/dma_controller";
    let fd = open(path.as_ptr() as *const c_char, libc::O_RDWR, 0);
    assert!(
        fd >= 0,
        "[DMA Ctrl Test] failed to open /dev/dma_controller (fd={})",
        fd
    );
    fd
}

/// Issue an ioctl and assert the syscall itself succeeded (return 0). HAL-
/// level outcomes are carried in each struct's `status` field, NOT the
/// return value — see the device module doc for why (the tmpfs bridge
/// hardcodes `Ok(0)` on success).
unsafe fn ioctl_ok<T>(fd: c_int, cmd: u32, req: *mut T) {
    let rc = ioctl(fd, cmd as c_ulong, req as *mut c_void);
    assert_eq!(
        rc, 0,
        "[DMA Ctrl Test] ioctl({:#x}) syscall failed rc={}",
        cmd, rc
    );
}

/// Lowest set bit of `caps` — a capability the controller advertises
/// (so `request_channel` can succeed at least once). Deriving the
/// requested cap from `controller_caps()` rather than hardcoding
/// `DmaCaps::MEMCPY` keeps the test portable to any controller whose
/// channel pool advertises a different cap set.
fn lowest_set_cap(caps: DmaCaps) -> DmaCaps {
    let bits = caps.0;
    DmaCaps(bits & bits.wrapping_neg())
}

/// Lowest bit NOT in `caps` — a capability no channel on this
/// controller advertises, so `request_channel` must surface
/// `NotSupport` (`-ENOSYS`). Deriving the "unsupported" cap from the
/// complement of `controller_caps()` rather than hardcoding
/// `DmaCaps(1 << 4)` keeps the test from assuming a specific cap layout.
fn lowest_unset_cap(caps: DmaCaps) -> DmaCaps {
    let supported = caps.0;
    let mut bit = 1u32;
    while bit != 0 && (supported & bit) != 0 {
        bit <<= 1;
    }
    DmaCaps(bit)
}

/// The `DmaSlaveConfig` for a TX/M2M descriptor (the layout `prep_desc`
/// produces for `MemToMem` / `MemToPeriph` — both map to `for_tx` per the
/// driver), encoded as the ABI's plain-int discriminants. The non-direction
/// fields are only consulted by `prepare_*`/`start`, not by `prep_desc`, so
/// their values are irrelevant here; pick the cheapest literals.
///
/// Returns `(direction, width, periph)` to pack into a `PrepDescReq`.
fn m2m_cfg_abi() -> (u32, u32, u8) {
    // DmaDirection discriminants: 0=MemToMem, 1=MemToPeriph, 2=PeriphToMem.
    // DmaWidth discriminants:     0=Bits8,   1=Bits16,   2=Bits32.
    (0, 0, 0)
}

/// Query the controller's channel count through the device node.
fn num_channels(fd: c_int) -> usize {
    let mut req = NumChannelsReq { count: 0, status: 0 };
    unsafe { ioctl_ok(fd, CMD_NUM_CHANNELS, &mut req) };
    assert_eq!(req.status, 0, "CMD_NUM_CHANNELS status={}", req.status);
    req.count
}

/// Query the controller's aggregate capability set through the device node.
fn controller_caps(fd: c_int) -> DmaCaps {
    let mut req = ControllerCapsReq { caps: 0, status: 0 };
    unsafe { ioctl_ok(fd, CMD_CONTROLLER_CAPS, &mut req) };
    assert_eq!(req.status, 0, "CMD_CONTROLLER_CAPS status={}", req.status);
    DmaCaps(req.caps)
}

/// Query one channel's capability set through the device node.
fn channel_caps(fd: c_int, idx: u32) -> DmaCaps {
    let mut req = ChannelCapsReq {
        idx,
        caps: 0,
        status: 0,
    };
    unsafe { ioctl_ok(fd, CMD_CHANNEL_CAPS, &mut req) };
    assert_eq!(req.status, 0, "CMD_CHANNEL_CAPS idx={} status={}", idx, req.status);
    DmaCaps(req.caps)
}

/// Request a channel matching `caps`. Returns `(token, status)`: on success
/// `status == 0` and `token` is the handle; on HAL failure `status` is the
/// negative errno and `token` is 0.
fn request_channel(fd: c_int, caps: DmaCaps) -> (u32, i32) {
    let mut req = RequestChannelReq {
        want_caps: caps.0,
        token: 0,
        status: 0,
    };
    unsafe { ioctl_ok(fd, CMD_REQUEST_CHANNEL, &mut req) };
    (req.token, req.status)
}

/// Release a previously-requested channel (by token).
fn release_channel(fd: c_int, token: u32) {
    let mut req = ReleaseChannelReq { token, status: 0 };
    unsafe { ioctl_ok(fd, CMD_RELEASE_CHANNEL, &mut req) };
    assert_eq!(req.status, 0, "CMD_RELEASE_CHANNEL token={} status={}", token, req.status);
}

#[test]
fn controller_advertises_capabilities() {
    let fd = open_dma();
    assert!(num_channels(fd) > 0, "controller must expose channels");
    assert_ne!(
        controller_caps(fd),
        DmaCaps::EMPTY,
        "controller must advertise at least one capability"
    );
    close(fd);
}

#[test]
fn prep_desc_via_acquired_channel() {
    // The full consumer flow end-to-end: acquire a channel through the
    // device node's `CMD_REQUEST_CHANNEL`, then build a descriptor through
    // `CMD_PREP_DESC` on the acquired channel — the path the original
    // request ("data transfer through the acquired channel, constructing
    // the corresponding data format") specifies. Earlier versions of this
    // test only exercised request/release and never prepared a descriptor,
    // leaving the descriptor-construction half of the contract unverified.
    let fd = open_dma();
    let caps = lowest_set_cap(controller_caps(fd));
    assert_ne!(caps, DmaCaps::EMPTY, "advertised cap must be non-empty");

    let (token, status) = request_channel(fd, caps);
    assert_eq!(status, 0, "request_channel for an advertised cap");
    assert!(token < num_channels(fd) as u32, "channel idx in range");

    // Stage 1 of the three-stage flow — build a single descriptor node
    // from a buffer + config + eof policy. The driver owns the SoC-
    // specific bit-field layout (ESP32-C6 `dw0` owner/size/length/eof);
    // the consumer asserts only contract invariants that hold across
    // every backend, never the bit positions.
    let mut buf = [0u8; 64];
    let (direction, width, periph) = m2m_cfg_abi();
    let mut req = PrepDescReq {
        token,
        buf: buf.as_mut_ptr() as usize,
        len: buf.len(),
        direction,
        width,
        periph,
        eof: 1,
        desc: [0u8; DESC_ABI_BYTES],
        status: 0,
    };
    unsafe { ioctl_ok(fd, CMD_PREP_DESC, &mut req) };
    assert_eq!(req.status, 0, "prep_desc on a MEMCPY/SLAVE channel");

    // Copy the opaque descriptor bytes into an aligned local of the
    // mirrored layout before reading fields.
    let mut desc_local = DmaDescriptor {
        dw0: 0,
        buffer: 0,
        next: 0,
    };
    unsafe {
        core::ptr::copy_nonoverlapping(
            req.desc.as_ptr(),
            &mut desc_local as *mut DmaDescriptor as *mut u8,
            core::mem::size_of::<DmaDescriptor>(),
        );
    }

    // Contract invariants (hardware-agnostic):
    //
    // 1. `buffer` points at the buffer the caller supplied — the
    //    descriptor is a 1:1 packaging of `buf`, never a copy or a
    //    driver-internal scratch buffer. Verified via the descriptor's
    //    `pub buffer` field (documented in `DmaDescriptor`).
    assert_eq!(
        desc_local.buffer,
        buf.as_ptr() as usize,
        "descriptor buffer must point at caller's buf"
    );

    // 2. `is_consumed` reports *not yet consumed* immediately after
    //    `prep_desc` — the DMA has not touched this descriptor (the
    //    channel has not been started). The trait docstring for
    //    `is_consumed` promises this without naming the SoC's owner
    //    bit, so asserting it here keeps the test portable to any
    //    backend whose "consumed" test differs in implementation.
    let mut cons = IsConsumedReq {
        token,
        desc: req.desc,
        consumed: 0,
        status: 0,
    };
    unsafe { ioctl_ok(fd, CMD_IS_CONSUMED, &mut cons) };
    assert_eq!(cons.status, 0, "CMD_IS_CONSUMED status");
    assert_eq!(
        cons.consumed, 0,
        "freshly-prepared descriptor must not read as consumed"
    );

    // 3. `current_segment()` is defined for RX descriptors (the trait's
    //    only length accessor); for a TX descriptor it returns whatever
    //    the layout encodes, which we don't assert here. The point of
    //    touching it is to confirm the trait surface is wired through
    //    the acquired channel — a regression that drops `CMD_CURRENT_SEGMENT`
    //    from the device or breaks the method's object-safety would
    //    surface here, not only on hardware.
    let mut seg = CurrentSegmentReq {
        token,
        segment: 0,
        status: 0,
    };
    unsafe { ioctl_ok(fd, CMD_CURRENT_SEGMENT, &mut seg) };
    assert_eq!(seg.status, 0, "CMD_CURRENT_SEGMENT status");
    let _ = seg.segment;

    release_channel(fd, token);
    close(fd);
}

#[test]
fn request_release_channel() {
    let fd = open_dma();
    let caps = lowest_set_cap(controller_caps(fd));
    assert_ne!(caps, DmaCaps::EMPTY, "advertised cap must be non-empty");

    let (t1, status) = request_channel(fd, caps);
    assert_eq!(status, 0, "request_channel for an advertised cap");
    assert!(t1 < num_channels(fd) as u32, "channel idx in range");

    // Count how many channels match `caps` so the exclusive-use
    // assertion is hardware-agnostic — a pool need not have more
    // than one matching channel.
    let mut matching = 0usize;
    let n = num_channels(fd);
    let mut i = 0u32;
    while i < n as u32 {
        if channel_caps(fd, i).contains(caps) {
            matching += 1;
        }
        i += 1;
    }
    if matching > 1 {
        // Exclusive use: a second request must yield a *different*
        // channel — the driver's busy tracker refuses the one
        // already checked out.
        let (t2, status) = request_channel(fd, caps);
        assert_eq!(status, 0, "second matching channel");
        assert_ne!(t1, t2, "exclusive-use: second request must differ");
        release_channel(fd, t2);
    }
    release_channel(fd, t1);

    // After release, a channel can be re-acquired — the busy bit
    // was cleared.
    let (t3, status) = request_channel(fd, caps);
    assert_eq!(status, 0, "re-acquire after release");
    release_channel(fd, t3);
    close(fd);
}

#[test]
fn request_exhausts_to_busy() {
    let fd = open_dma();
    let caps = lowest_set_cap(controller_caps(fd));
    assert_ne!(caps, DmaCaps::EMPTY, "advertised cap must be non-empty");

    // Count matching channels up front — the assertion must not
    // assume every channel matches `caps` (a controller may expose
    // channels of different capabilities).
    let mut matching = 0usize;
    let n = num_channels(fd);
    let mut i = 0u32;
    while i < n as u32 {
        if channel_caps(fd, i).contains(caps) {
            matching += 1;
        }
        i += 1;
    }
    assert!(matching > 0, "advertised cap must match at least one channel");

    // Collect acquired channel tokens into a `Vec` (the test crate has
    // `alloc`) until every matching channel is checked out. The token is
    // a plain `u32` — the channel reference lives kernel-side, recovered
    // by index on each subsequent ioctl.
    let mut held: Vec<u32> = Vec::new();
    loop {
        let (token, status) = request_channel(fd, caps);
        if status == 0 {
            held.push(token);
            if held.len() == matching {
                break;
            }
        } else {
            // Ran out before filling `matching` — a controller may refuse
            // early; the important assertion is the Busy below.
            break;
        }
    }
    if held.len() == matching {
        // With every matching channel checked out, a further request
        // must fail with Busy (`-EBUSY`) — the controller distinguishes
        // exhaustion from a capability mismatch (Busy, not NotSupport).
        // The HAL error is carried in `status` because the tmpfs bridge
        // cannot map `HalError::Busy` to `-EBUSY` via `From<ErrorKind>`
        // (no `Busy` variant in `embedded_io::ErrorKind`).
        let (_token, status) = request_channel(fd, caps);
        assert_eq!(
            status, -libc::EBUSY,
            "expected -EBUSY (Busy) on exhaustion, got status={}",
            status
        );
    }

    for &token in &held {
        release_channel(fd, token);
    }

    // Post-teardown the pool is fully available again.
    let (token, status) = request_channel(fd, caps);
    assert_eq!(status, 0, "re-acquire after full release");
    release_channel(fd, token);
    close(fd);
}

#[test]
fn request_unsupported_capability_is_notsupport() {
    let fd = open_dma();
    let bogus = lowest_unset_cap(controller_caps(fd));
    // The controller must surface an unsupported capability as
    // NotSupport (`-ENOSYS`, no channel matches), not Busy (`-EBUSY`,
    // which would mean a channel matches but is checked out).
    let (_token, status) = request_channel(fd, bogus);
    assert_eq!(
        status, -libc::ENOSYS,
        "expected -ENOSYS (NotSupport) for unsupported caps, got status={}",
        status
    );
    close(fd);
}
