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

//! Generic DMA controller device.
//!
//! Exposes `/dev/dma_controller`, giving userspace access to the board's DMA
//! controller through the portable HAL facade. The device is generic over
//! `T: DmaController + Sync`: a board constructs it in `init_devices()`,
//! injecting its concrete `dma0` controller singleton as `inner: &'static T`.
//! No SoC driver type is named in this module, so a future board exposing a
//! `dma0` controller picks the device up unchanged. Gated on
//! `CONFIG_DMA_CONTROLLER` (cfg `dma_controller`); boards select it from their
//! `SOC_*` Kconfig block when their SoC exposes a DMA controller.
//!
//! # Exposed capability: M2M copy + DMA control plane
//!
//! The device exposes two families of ioctl:
//!
//! **M2M transfer** (one-shot data plane):
//!
//! - `CMD_MEMCPY` (0x1002): the device runs *one* DMA M2M copy between two
//!   caller-supplied buffers. The `arg` points to an `M2mUserReq { src, dst,
//!   len }` describing the transfer. The device does NOT allocate, fill, or
//!   compare the buffers — it is a pure "move these bytes via DMA" primitive.
//!   The caller owns buffer lifetime, contents, and verification.
//!
//! **Control plane** (channel bookkeeping / descriptor construction):
//!
//! - `CMD_NUM_CHANNELS` (0x1003), `CMD_CONTROLLER_CAPS` (0x1004),
//!   `CMD_CHANNEL_CAPS` (0x1005): introspection — how many channels, what the
//!   controller advertises, what a given channel advertises.
//! - `CMD_REQUEST_CHANNEL` (0x1006) / `CMD_RELEASE_CHANNEL` (0x1007): acquire
//!   a channel for exclusive use and hand it back. The request returns an
//!   opaque `token: u32` — the handle userspace holds across ioctls.
//! - `CMD_PREP_DESC` (0x1008) / `CMD_IS_CONSUMED` (0x1009) /
//!   `CMD_CURRENT_SEGMENT` (0x100a): operate on an acquired channel (by
//!   `token`), mirroring the `DmaChannel` trait methods that do not start/stop
//!   a transfer.
//!
//! # Output protocol (why every response carries a `status` field)
//!
//! The tmpfs ioctl bridge (`vfs::tmpfs::InodeOps::ioctl`) returns `Ok(0)` on
//! success regardless of what the device returns — it discards the device's
//! `Ok(())` and substitutes literal `0`. So a non-zero value (a handle token, a
//! channel count, a capability bitmask, a descriptor, a consumed flag) *cannot*
//! be carried by the ioctl *return value*. Every output field is written
//! through the `arg` pointer into a `#[repr(C)]` in-out struct instead.
//!
//! The same bridge maps `Device::ioctl`'s `Err(ErrorKind)` to a negative errno
//! via `From<ErrorKind> for Error` — but `embedded_io::ErrorKind` has no `Busy`
//! variant, so the errno channel can never yield `-EBUSY`. Since a consumer
//! must distinguish `HalError::Busy` (channel pool exhausted) from
//! `HalError::NotSupport` (capability not advertised), the HAL error is
//! translated to an errno (`Busy→-EBUSY`, `NotSupport→-ENOSYS`, …) and written
//! into a trailing `status: i32` field of each response struct. The ioctl
//! return value is reserved for "command recognized / arg non-null" (`0`) vs
//! "unknown command / null arg" (`-ENOSYS` / `-EINVAL`).
//!
//! # Channel handle = channel index (no kernel-side table)
//!
//! `request_channel` returns a `&'static Self::Channel` — the reference *is*
//! the handle. Userspace cannot hold a Rust reference across ioctls, so the
//! device hands out the channel's `idx()` (a `u32`) as the token. Because
//! channels are ZST singletons and `channel(idx)` does not consult the busy
//! tracker, the device recovers the ref from the token with a plain
//! `self.inner.channel(token)` on each subsequent ioctl. The driver's own
//! busy-tracker keeps the channel exclusively checked out between
//! `CMD_REQUEST_CHANNEL` and `CMD_RELEASE_CHANNEL`; the device adds no
//! duplicate tracking.
//!
//! M2M is exposed first because it is the one DMA capability that has no
//! pre-existing in-kernel consumer. Slave/peripheral DMA (I2S, SPI, ...) is
//! wired through the corresponding in-kernel drivers and is NOT routed
//! through this device; adding a slave-transfer ioctl here later would be a
//! separate capability extension, not a change to what the device *is*.
//!
//! # Safety precondition (board responsibility)
//!
//! `CMD_MEMCPY` dereferences userspace-supplied pointers. This is only sound
//! on a SoC whose userspace pointers are physical SRAM addresses (no MMU, or
//! an identity-mapped memory model). The HAL does NOT enforce this; a board
//! selecting `CONFIG_DMA_CONTROLLER` must guarantee it. See the board's
//! `init_devices()` for the SoC-specific rationale (ESP32-C6: RV32IMAC, no
//! MMU, `VIRT_OFFSET = 0`, SRAM uncached).

use crate::devices::{Device, DeviceClass, DeviceId, DeviceManager};
use alloc::{string::String, sync::Arc};
use blueos_hal::dma::{DmaCaps, DmaChannel, DmaController, DmaDirection, DmaPeriphId, DmaSlaveConfig, DmaWidth};
use blueos_hal::err::HalError;
use embedded_io::ErrorKind;

/// ioctl command: run one DMA M2M copy between caller-supplied buffers.
/// `arg` points to an `M2mUserReq`. The device does not allocate, fill, or
/// compare — it is a pure DMA-move primitive. Returns `Ok` on a successful
/// transfer (no data-comparison), `Err` on a hardware error.
pub const CMD_MEMCPY: u32 = 0x1002;

// ─────────────────────────────────────────────────────────────────
//  Control-plane ioctl commands (0x1003 .. 0x100a).
//
//  Each takes a single in-out `#[repr(C)]` struct through `arg`: the caller
//  fills the input fields, the device writes the output fields (always
//  including a trailing `status: i32`). See the module doc for why output
//  flows through the pointer rather than the ioctl return value.
// ─────────────────────────────────────────────────────────────────

/// ioctl command: query the controller's channel count.
/// `arg` → `NumChannelsReq` (output only).
pub const CMD_NUM_CHANNELS: u32 = 0x1003;
/// ioctl command: query the union of every channel's capabilities.
/// `arg` → `ControllerCapsReq` (output only).
pub const CMD_CONTROLLER_CAPS: u32 = 0x1004;
/// ioctl command: query one channel's capabilities. `arg` → `ChannelCapsReq`.
pub const CMD_CHANNEL_CAPS: u32 = 0x1005;
/// ioctl command: request a channel for exclusive use; returns a token.
/// `arg` → `RequestChannelReq`.
pub const CMD_REQUEST_CHANNEL: u32 = 0x1006;
/// ioctl command: release a previously-requested channel. `arg` →
/// `ReleaseChannelReq`.
pub const CMD_RELEASE_CHANNEL: u32 = 0x1007;
/// ioctl command: build a descriptor on an acquired channel. `arg` →
/// `PrepDescReq`.
pub const CMD_PREP_DESC: u32 = 0x1008;
/// ioctl command: test whether a descriptor has been consumed by the DMA.
/// `arg` → `IsConsumedReq`.
pub const CMD_IS_CONSUMED: u32 = 0x1009;
/// ioctl command: query an acquired channel's current segment index. `arg` →
/// `CurrentSegmentReq`.
pub const CMD_CURRENT_SEGMENT: u32 = 0x100a;

/// Max descriptor bytes carried through the ABI. Covers the 12-byte RV32
/// `DmaDescriptor` (`dw0: u32, buffer: *mut u8, next: *mut DmaDescriptor`)
/// with slack for a 64-bit-pointer backend; the device copies exactly
/// `size_of::<<T::Channel as DmaChannel>::Desc()` bytes.
pub const DESC_ABI_BYTES: usize = 16;

/// Caller-supplied M2M transfer descriptor, passed via `ioctl(CMD_MEMCPY)`
/// `arg`. `src` and `dst` are userspace buffer pointers; `len` is the byte
/// count (must be equal for both buffers and ≤ 4095 — this mirrors the GDMA
/// descriptor `size` field width, 12 bits / `DW0_SIZE_MASK`; a controller with
/// a wider descriptor field may raise this cap).
///
/// `#[repr(C)]` makes the layout ABI-stable across the userspace app and
/// the kernel ioctl handler. The struct is small enough to pass by pointer
/// through the single `arg: usize` ioctl argument.
#[repr(C)]
pub struct M2mUserReq {
    /// Source buffer (write-back side) address.
    pub src: usize,
    /// Destination buffer (read-back side) address.
    pub dst: usize,
    /// Transfer length in bytes (≤ 4095).
    pub len: usize,
}

// ─────────────────────────────────────────────────────────────────
//  Control-plane in-out structs.
//
//  Field order: input fields first (caller-filled), then output fields
//  (device-filled), with `status: i32` always last. Explicit padding is
//  avoided by ordering fields so `#[repr(C)]` lays them out identically on
//  both sides without depending on enum discriminant reprs (`DmaDirection` /
//  `DmaWidth` are plain enums and cross the ABI as explicit `u32` / `u8`).
// ─────────────────────────────────────────────────────────────────

/// `CMD_NUM_CHANNELS`: output the controller's channel count.
#[repr(C)]
pub struct NumChannelsReq {
    /// Output: number of channels the controller exposes.
    pub count: usize,
    /// Output: 0 on success, negative errno on HAL error.
    pub status: i32,
}

/// `CMD_CONTROLLER_CAPS`: output the union of every channel's capabilities.
#[repr(C)]
pub struct ControllerCapsReq {
    /// Output: `DmaCaps` bits (`controller_caps().0`).
    pub caps: u32,
    /// Output: 0 on success, negative errno on HAL error.
    pub status: i32,
}

/// `CMD_CHANNEL_CAPS`: query one channel's capability set.
#[repr(C)]
pub struct ChannelCapsReq {
    /// Input: channel index to query.
    pub idx: u32,
    /// Output: `DmaCaps` bits of channel `idx`.
    pub caps: u32,
    /// Output: 0 on success, `-EINVAL` if `idx` out of range.
    pub status: i32,
}

/// `CMD_REQUEST_CHANNEL`: acquire a channel matching `want_caps`.
///
/// On success `token` holds the channel's `idx()` — callers pass it back on
/// `CMD_RELEASE_CHANNEL` / `CMD_PREP_DESC` / `CMD_IS_CONSUMED` /
/// `CMD_CURRENT_SEGMENT`. On failure `token` is 0 and `status` is `-EBUSY`
/// (pool exhausted) or `-ENOSYS` (capability not advertised).
#[repr(C)]
pub struct RequestChannelReq {
    /// Input: capability set the caller wants (`DmaCaps` bits).
    pub want_caps: u32,
    /// Output: acquired channel's index (the handle token).
    pub token: u32,
    /// Output: 0 on success, negative errno on HAL error.
    pub status: i32,
}

/// `CMD_RELEASE_CHANNEL`: return a channel previously acquired via
/// `CMD_REQUEST_CHANNEL`.
#[repr(C)]
pub struct ReleaseChannelReq {
    /// Input: token returned by `CMD_REQUEST_CHANNEL`.
    pub token: u32,
    /// Output: 0 on success, negative errno on HAL error.
    pub status: i32,
}

/// `CMD_PREP_DESC`: build a descriptor on an acquired channel.
///
/// `direction` / `width` are the `u32` / `u8` discriminant encodings of
/// `DmaDirection` / `DmaWidth` (0/1/2 in declaration order); `periph` is the
/// raw `DmaPeriphId.0`. On success `desc` carries the descriptor bytes and
/// `status` is 0.
#[repr(C)]
pub struct PrepDescReq {
    /// Input: token returned by `CMD_REQUEST_CHANNEL`.
    pub token: u32,
    /// Input: buffer address (userspace SRAM pointer).
    pub buf: usize,
    /// Input: buffer length in bytes.
    pub len: usize,
    /// Input: `DmaDirection` discriminant (0=MemToMem, 1=MemToPeriph, 2=PeriphToMe).
    pub direction: u32,
    /// Input: `DmaWidth` discriminant (0=Bits8, 1=Bits16, 2=Bits32).
    pub width: u32,
    /// Input: `DmaPeriphId.0` (peripheral request-line selector).
    pub periph: u8,
    /// Input: 1 if this descriptor sets end-of-frame, 0 otherwise.
    pub eof: u8,
    /// Output: descriptor bytes (`size_of::<Desc>` valid bytes, rest zeroed).
    pub desc: [u8; DESC_ABI_BYTES],
    /// Output: 0 on success, negative errno on HAL error.
    pub status: i32,
}

/// `CMD_IS_CONSUMED`: test whether a descriptor has been consumed by the DMA.
#[repr(C)]
pub struct IsConsumedReq {
    /// Input: token returned by `CMD_REQUEST_CHANNEL`.
    pub token: u32,
    /// Input: descriptor bytes (as produced by `CMD_PREP_DESC`).
    pub desc: [u8; DESC_ABI_BYTES],
    /// Output: 1 if the DMA has consumed the descriptor, 0 otherwise.
    pub consumed: u8,
    /// Output: 0 on success, negative errno on HAL error.
    pub status: i32,
}

/// `CMD_CURRENT_SEGMENT`: query an acquired channel's current segment index.
#[repr(C)]
pub struct CurrentSegmentReq {
    /// Input: token returned by `CMD_REQUEST_CHANNEL`.
    pub token: u32,
    /// Output: current segment index.
    pub segment: usize,
    /// Output: 0 on success, negative errno on HAL error.
    pub status: i32,
}

/// Generic DMA controller device.
///
/// Holds a `&'static T: DmaController + Sync` injected by the board's
/// `init_devices()`. Exposes `CMD_MEMCPY` (one-shot M2M copy) plus the
/// control-plane ioctls (`CMD_NUM_CHANNELS` … `CMD_CURRENT_SEGMENT`) that
/// mirror the `DmaController` / `DmaChannel` trait surface across the VFS
/// boundary — naming no SoC symbol.
///
/// `T: Sync` (not just `DmaController`) is required because `PlatPeri:
/// 'static` does not imply `Sync`, and `Device: Send + Sync` demands
/// `&'static T` be `Send + Sync`. The concrete controller (`Esp32c6Gdma`)
/// satisfies this via a manual `unsafe impl Sync` in the driver; the device
/// struct then auto-derives `Send + Sync` with no manual unsafe impl.
pub struct DmaControllerDevice<T: DmaController + Sync> {
    inner: &'static T,
    name: String,
    id: DeviceId,
}

impl<T: DmaController + Sync> DmaControllerDevice<T> {
    /// Construct the device wrapping a board-supplied controller singleton.
    /// `name`/`id` are filled by [`register`](Self::register); this builder
    /// holds the controller ref until then.
    pub fn new(inner: &'static T) -> Self {
        Self {
            inner,
            name: String::new(),
            id: DeviceId::new(0, 0),
        }
    }

    /// Register this device as a char device under `name` with device id `id`.
    pub fn register(self, name: String, id: DeviceId) -> Result<(), ErrorKind> {
        let device = Arc::new(Self {
            inner: self.inner,
            name,
            id,
        });
        DeviceManager::get().register_device(device.name.clone(), device)
    }

    // ───────────────────────────────────────────────────────────────
    //  Control-plane helpers (private).
    // ───────────────────────────────────────────────────────────────

    /// Translate a `HalError` into a negative errno for the `status` out-field.
    /// `From<ErrorKind>` cannot produce `-EBUSY` (no `Busy` variant in
    /// `embedded_io::ErrorKind`), so HAL errors that must be distinguishable by
    /// the caller (Busy vs NotSupport) are carried here, not via the ioctl
    /// return value.
    fn hal_err_to_status(e: HalError) -> i32 {
        match e {
            HalError::Busy => -libc::EBUSY,
            HalError::NotSupport => -libc::ENOSYS,
            HalError::InvalidParam => -libc::EINVAL,
            HalError::NoMemory => -libc::ENOMEM,
            HalError::Timeout => -libc::ETIMEDOUT,
            _ => -libc::EIO,
        }
    }

    /// Recover a `&'static` channel reference from a userspace token. The token
    /// IS the channel index (see the module doc): `channel(idx)` does not
    /// consult the busy tracker, so this works whether or not the channel is
    /// currently checked out. Returns `-EINVAL` (as an `Err`) for an
    /// out-of-range index.
    fn channel_by_token(&self, token: u32) -> Result<&'static T::Channel, i32> {
        match self.inner.channel(token as usize) {
            Some(ch) => Ok(ch),
            None => Err(-libc::EINVAL),
        }
    }

    /// Reconstruct a `DmaSlaveConfig` from the ABI's plain-int discriminants.
    /// `DmaDirection` / `DmaWidth` are plain enums (no `#[repr]`), so their
    /// discriminants are not ABI-stable; the device `match`es on the caller's
    /// `u32`/`u8` rather than transmuting. Invalid discriminant → `InvalidInput`.
    fn cfg_from_abi(direction: u32, width: u32, periph: u8) -> Result<DmaSlaveConfig, ErrorKind> {
        let direction = match direction {
            0 => DmaDirection::MemToMem,
            1 => DmaDirection::MemToPeriph,
            2 => DmaDirection::PeriphToMem,
            _ => return Err(ErrorKind::InvalidInput),
        };
        let width = match width {
            0 => DmaWidth::Bits8,
            1 => DmaWidth::Bits16,
            2 => DmaWidth::Bits32,
            _ => return Err(ErrorKind::InvalidInput),
        };
        Ok(DmaSlaveConfig {
            direction,
            width,
            periph: DmaPeriphId(periph),
        })
    }

    /// Run one DMA M2M copy between caller-supplied buffers. The device
    /// does NOT allocate, fill, or compare — the caller owns buffer lifetime
    /// and contents. Returns `Ok` when the DMA engine reports `IN_SUC_EOF`
    /// (transfer complete), `Err` on a hardware error.
    ///
    /// # Safety precondition (board responsibility)
    ///
    /// This dereferences userspace-supplied pointers. It is only sound on a
    /// SoC whose userspace pointers are physical SRAM addresses (no MMU, or
    /// identity-mapped). The HAL does NOT enforce this; a board enabling
    /// `CONFIG_DMA_CONTROLLER` must guarantee it. See the board's
    /// `init_devices()` for the SoC-specific rationale.
    pub fn run_memcpy(&self, req: &M2mUserReq) -> Result<(), ErrorKind> {
        // Conservative cap: mirrors the GDMA descriptor `size` field width
        // (12 bits / DW0_SIZE_MASK = 0xfff). A controller with a wider field
        // may raise this.
        if req.len == 0 || req.len > 0xfff {
            return Err(ErrorKind::InvalidInput);
        }
        if req.src == 0 || req.dst == 0 {
            return Err(ErrorKind::InvalidInput);
        }

        // Build mutable slices over caller memory and let the driver move
        // the bytes. `m2m_transfer` takes `&mut [u8]` on both sides; the src
        // side is only read by the DMA outlink, so the `&mut` aliasing is
        // benign in practice.
        // SAFETY: the board (via register()) guarantees userspace ptr deref
        // is sound on this SoC — no MMU / identity-mapped memory model, so
        // the pointers are accessible SRAM of `len` bytes.
        let src = unsafe { core::slice::from_raw_parts_mut(req.src as *mut u8, req.len) };
        let dst = unsafe { core::slice::from_raw_parts_mut(req.dst as *mut u8, req.len) };

        log::info!(
            "[DMA] M2M: src=0x{:08x} dst=0x{:08x} len={}",
            req.src,
            req.dst,
            req.len
        );

        // Acquire a channel through the portable HAL facade (no SoC driver
        // type named), run the copy on the trait-object reference, and
        // release on every path so the BUSY bit is cleared.
        let ch = self.inner.request_channel(DmaCaps::MEMCPY).map_err(|e| {
            log::error!("[DMA] M2M: channel request {:?}", e);
            ErrorKind::Other
        })?;
        let result = ch.m2m_transfer(src, dst);
        self.inner.release_channel(ch);

        match result {
            Ok(()) => Ok(()),
            Err(e) => {
                log::error!("[DMA] M2M error: {:?}", e);
                Err(ErrorKind::Other)
            }
        }
    }
}

impl<T: DmaController + Sync> Device for DmaControllerDevice<T> {
    fn name(&self) -> String {
        self.name.clone()
    }

    fn class(&self) -> DeviceClass {
        DeviceClass::Char
    }

    fn id(&self) -> DeviceId {
        self.id
    }

    fn open(&self) -> Result<(), ErrorKind> {
        Ok(())
    }

    fn read(&self, _pos: u64, _buf: &mut [u8], _is_nonblocking: bool) -> Result<usize, ErrorKind> {
        Err(ErrorKind::Unsupported)
    }

    fn write(&self, _pos: u64, _buf: &[u8], _is_nonblocking: bool) -> Result<usize, ErrorKind> {
        Err(ErrorKind::Unsupported)
    }

    fn ioctl(&self, request: u32, arg: usize) -> Result<(), ErrorKind> {
        // Null `arg` is rejected up-front for every command (the tmpfs bridge
        // turns `Err(ErrorKind::InvalidInput)` into `-EINVAL` for userspace).
        if arg == 0 {
            return Err(ErrorKind::InvalidInput);
        }
        match request {
            CMD_MEMCPY => {
                // `arg` points to an `M2mUserReq` in the caller's address
                // space. The board guarantees userspace pointer deref is
                // sound (see the module safety precondition).
                // SAFETY: board guarantees `arg` points to a readable
                // `M2mUserReq` in accessible SRAM (no MMU on this SoC).
                let req = unsafe { &*(arg as *const M2mUserReq) };
                self.run_memcpy(req)
            }

            // ── Control plane ──
            //
            // Each arm casts `arg` to a `&mut Req` (in-out: the device writes
            // output fields incl. `status`), calls the HAL, and writes the
            // result. `Ok(())` → userspace sees `0`; HAL errors are encoded in
            // `status` (full fidelity, incl. `-EBUSY`).

            CMD_NUM_CHANNELS => {
                // SAFETY: board guarantees `arg` points to a writable
                // `NumChannelsReq` in accessible SRAM (no MMU on this SoC).
                let req = unsafe { &mut *(arg as *mut NumChannelsReq) };
                req.count = self.inner.num_channels();
                req.status = 0;
                Ok(())
            }
            CMD_CONTROLLER_CAPS => {
                // SAFETY: as above.
                let req = unsafe { &mut *(arg as *mut ControllerCapsReq) };
                req.caps = self.inner.controller_caps().0;
                req.status = 0;
                Ok(())
            }
            CMD_CHANNEL_CAPS => {
                // SAFETY: as above.
                let req = unsafe { &mut *(arg as *mut ChannelCapsReq) };
                match self.inner.channel(req.idx as usize) {
                    Some(ch) => {
                        req.caps = ch.capabilities().0;
                        req.status = 0;
                    }
                    None => {
                        req.caps = 0;
                        req.status = -libc::EINVAL;
                    }
                }
                Ok(())
            }
            CMD_REQUEST_CHANNEL => {
                // SAFETY: board guarantees `arg` points to a writable
                // `RequestChannelReq` in accessible SRAM (no MMU on this SoC).
                let req = unsafe { &mut *(arg as *mut RequestChannelReq) };
                match self.inner.request_channel(DmaCaps(req.want_caps)) {
                    Ok(ch) => {
                        req.token = ch.idx() as u32;
                        req.status = 0;
                    }
                    Err(e) => {
                        req.token = 0;
                        req.status = Self::hal_err_to_status(e);
                    }
                }
                Ok(())
            }
            CMD_RELEASE_CHANNEL => {
                // SAFETY: as above.
                let req = unsafe { &mut *(arg as *mut ReleaseChannelReq) };
                // The channel is recovered by index and released. If the token
                // is out of range there is nothing to release — surface
                // `-EINVAL` but still return `Ok(())` (recognized command).
                match self.channel_by_token(req.token) {
                    Ok(ch) => {
                        self.inner.release_channel(ch);
                        req.status = 0;
                    }
                    Err(st) => {
                        req.status = st;
                    }
                }
                Ok(())
            }
            CMD_PREP_DESC => {
                // SAFETY: board guarantees `arg` points to a writable
                // `PrepDescReq` in accessible SRAM (no MMU on this SoC). `buf`
                // is a separate userspace pointer dereferenced below under the
                // same board precondition.
                let req = unsafe { &mut *(arg as *mut PrepDescReq) };

                // Recover the channel + validate the config discriminants first
                // — cheap rejections before touching the buffer pointer.
                let ch = match self.channel_by_token(req.token) {
                    Ok(ch) => ch,
                    Err(st) => {
                        req.status = st;
                        return Ok(());
                    }
                };
                let cfg = match Self::cfg_from_abi(req.direction, req.width, req.periph) {
                    Ok(cfg) => cfg,
                    Err(_) => {
                        req.status = -libc::EINVAL;
                        return Ok(());
                    }
                };
                if req.buf == 0 || req.len == 0 {
                    req.status = -libc::EINVAL;
                    return Ok(());
                }

                // SAFETY: board guarantees `req.buf` is accessible SRAM of
                // `req.len` bytes (same precondition as `CMD_MEMCPY`).
                let buf = unsafe { core::slice::from_raw_parts_mut(req.buf as *mut u8, req.len) };
                let eof = req.eof != 0;
                match ch.prep_desc(buf, &cfg, eof) {
                    Ok(desc) => {
                        // Copy the descriptor bytes out as an opaque blob. The
                        // device cannot name `<T::Channel as DmaChannel>::Desc`,
                        // so it copies `size_of` bytes into the fixed `[u8;
                        // DESC_ABI_BYTES]` field and zeroes the slack.
                        let desc_bytes =
                            unsafe { core::slice::from_raw_parts(
                                &desc as *const _ as *const u8,
                                core::mem::size_of::<<T::Channel as DmaChannel>::Desc>(),
                            ) };
                        req.desc = [0u8; DESC_ABI_BYTES];
                        let n = desc_bytes.len().min(DESC_ABI_BYTES);
                        req.desc[..n].copy_from_slice(&desc_bytes[..n]);
                        req.status = 0;
                    }
                    Err(e) => {
                        req.status = Self::hal_err_to_status(e);
                    }
                }
                Ok(())
            }
            CMD_IS_CONSUMED => {
                // SAFETY: board guarantees `arg` points to a writable
                // `IsConsumedReq` in accessible SRAM (no MMU on this SoC).
                let req = unsafe { &mut *(arg as *mut IsConsumedReq) };
                let ch = match self.channel_by_token(req.token) {
                    Ok(ch) => ch,
                    Err(st) => {
                        req.status = st;
                        return Ok(());
                    }
                };
                // Reconstruct a descriptor value from the caller's bytes. The
                // device cannot name the `Desc` type, so it places the bytes in
                // a `MaybeUninit` of the right size and reads a reference.
                let desc_size = core::mem::size_of::<<T::Channel as DmaChannel>::Desc>();
                if desc_size > DESC_ABI_BYTES {
                    req.status = -libc::EINVAL;
                    return Ok(());
                }
                let mut desc_storage: core::mem::MaybeUninit<
                    <T::Channel as DmaChannel>::Desc,
                > = core::mem::MaybeUninit::uninit();
                // SAFETY: `desc_storage` has `desc_size` valid bytes of room;
                // we copy exactly `desc_size` from the caller's in-field.
                unsafe {
                    core::ptr::copy_nonoverlapping(
                        req.desc.as_ptr(),
                        desc_storage.as_mut_ptr() as *mut u8,
                        desc_size,
                    );
                }
                // SAFETY: the bytes came from a prior `CMD_PREP_DESC` (or a
                // `Default`-zeroed caller init), so the value is bit-valid for
                // `Desc: Copy + Default`.
                let desc = unsafe { &*desc_storage.as_ptr() };
                req.consumed = if ch.is_consumed(desc) { 1 } else { 0 };
                req.status = 0;
                Ok(())
            }
            CMD_CURRENT_SEGMENT => {
                // SAFETY: board guarantees `arg` points to a writable
                // `CurrentSegmentReq` in accessible SRAM (no MMU on this SoC).
                let req = unsafe { &mut *(arg as *mut CurrentSegmentReq) };
                match self.channel_by_token(req.token) {
                    Ok(ch) => {
                        req.segment = ch.current_segment();
                        req.status = 0;
                    }
                    Err(st) => {
                        req.segment = 0;
                        req.status = st;
                    }
                }
                Ok(())
            }

            _ => Err(ErrorKind::Unsupported),
        }
    }
}
