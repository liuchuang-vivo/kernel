// Copyright (c) 2025 vivo Mobile Communication Co., Ltd.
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

//! DMA subsystem hardware abstraction layer.
//!
//! Models the Linux dmaengine provider-consumer split:
//! - [`DmaController`] trait plays the role of `struct dma_device`: it owns
//!   a block's channel pool and is the unit a board registers as a singleton
//!   (the "DMA device" surface for `request_channel`/`release_channel`).
//! - [`DmaChannel`] trait plays the role of `struct dma_chan`: the
//!   per-channel method-set contract that a controller driver implements for
//!   each channel type it exposes.
//! - The associated [`DmaChannel::Desc`] type plays the role of
//!   `dma_async_tx_descriptor`: the concrete descriptor layout is SoC-private
//!   and stays inside the driver crate, invisible to this layer.
//! - The `prep_desc` / `prepare_*` / `start` methods mirror the
//!   `prep_*` / `tx_submit` / `issue_pending` three-stage async flow.
//! - [`DmaCallback`] plays the role of the `dmaengine` completion callback.
//!
//! # Design constraints
//!
//! The HAL crate is `#![no_std]` without `alloc`. All runtime state therefore
//! lives in `static` storage inside the driver crate (per-channel state
//! arrays indexed by the channel number), protected by disabling interrupts
//! — never on the heap.
//!
//! # Descriptor ownership split
//!
//! `no_std` without `alloc` forces descriptor storage to live with the
//! consumer (e.g. an I2S ring is a `static` array). The `Desc` type is
//! therefore exposed to the consumer as an associated type, but **the
//! consumer must not touch its bit-fields** — all bit-field manipulation
//! (owner/eof/size, register address reads) is hoisted into the trait
//! methods below. That keeps the unsafe, SoC-specific detail in one place
//! (the driver `impl`), so swapping SoCs only swaps the `impl DmaChannel`.
//!
//! # Design precedent
//!
//! The three-stage `prep_*` / `prepare_*` / `start` flow and the cyclic
//! refill model are drawn from the out-of-tree VDC audio driver
//! (`lc/vdc_ui_audio:driver/src/dma/esp32c6_gdma.rs`), which is not in this
//! kernel tree. References below to "the I2S driver" mean that precedent,
//! not an in-tree I2S crate (none exists under `kernel/driver/src/` yet).
//! Quoting it as the anchor keeps the design rationale auditable; when an
//! I2S driver lands in-tree it should adopt this HAL rather than the
//! inverse.

use crate::{err::Result, Configuration, PlatPeri};

/// Transfer direction.
///
/// Mirrors the Linux `DMA_MEM_TO_MEM` / `DMA_MEM_TO_DEV` /
/// `DMA_DEV_TO_MEM` enumeration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmaDirection {
    /// Memory to memory (the controller moves data between two RAM
    /// buffers, no peripheral involved).
    MemToMem,
    /// Memory to peripheral (TX path: RAM → peripheral FIFO).
    MemToPeriph,
    /// Peripheral to memory (RX path: peripheral FIFO → RAM).
    PeriphToMem,
}

/// Transfer data width.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmaWidth {
    Bits8,
    Bits16,
    Bits32,
}

/// Peripheral request-line selector.
///
/// An **opaque, board-provided** token naming which peripheral request line
/// a slave transfer should be routed to. The HAL deliberately does **not**
/// define the numeric encoding: the value inside the newtype is SoC-specific
/// (ESP32-C6 `PERI_SEL` 6-bit field, GD32 `SUBPERI0..7`, …) and encoding that
/// here would leak vendor hardware detail into the HAL. Each board owns a
/// `dma_peri` module of named constants (`pub const I2S0: DmaPeriphId = …`)
/// so consumers write `dma_peri::I2S0` rather than a magic number; the
/// controller driver translates the token into the hardware register value
/// internally. M2M transfers ignore this field (the `MEM_TRANS_EN` bridge
/// routes the TX FIFO back into the RX FIFO with no peripheral involved).
///
/// # Construction convention
///
/// The inner `u8` is `pub` only because the board layer's `dma_peri`
/// constants must initialize it. Runtime consumers should obtain tokens
/// from `dma_peri` rather than constructing `DmaPeriphId(_)` literals
/// themselves — a literal like `DmaPeriphId(0)` bakes a vendor `PERI_SEL`
/// encoding into the consumer, which is exactly the leak the opaque
/// newtype exists to prevent. (The kernel's own tests do use literals,
/// but they exercise the driver, not the HAL contract; production paths
/// must go through `dma_peri`.)
#[derive(Debug, Clone, Copy)]
pub struct DmaPeriphId(pub u8);

/// Channel capability flags.
///
/// Mirrors the Linux `dma_cap_mask_t` / `DMA_CAP_*` set. Implemented as a
/// newtype over `u32` with named constants rather than a `bitflags!` macro
/// so the HAL crate stays dependency-free; driver and consumer code can
/// wrap this in `bitflags!` if convenient.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DmaCaps(pub u32);

impl DmaCaps {
    /// Empty capability set.
    pub const EMPTY: Self = Self(0);
    /// Channel supports memory-to-memory transfers (`DMA_MEMCPY`).
    pub const MEMCPY: Self = Self(1 << 0);
    /// Channel supports peripheral slave TX/RX (`DMA_SLAVE`).
    pub const SLAVE: Self = Self(1 << 1);
    /// Channel supports a perpetual ring with per-segment reclamation
    /// (`DMA_CYCLIC`, e.g. continuous audio).
    pub const CYCLIC: Self = Self(1 << 2);
    /// Channel supports scatter-gather chains (`DMA_SG`).
    pub const SG: Self = Self(1 << 3);

    /// Whether `self` contains all bits of `other`.
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    /// Set union: `self | other`.
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

/// Completion event delivered to a [`DmaCallback`].
///
/// DMA hardware reports completion through two distinct mechanisms, so the
/// trait models two event kinds rather than one:
///
/// - [`DmaEvent::OneshotDone`] fires once when an entire chain has been
///   consumed (ESP32-C6 `IN_SUC_EOF` / `OUT_TOTAL_EOF`).
/// - [`DmaEvent::SegmentConsumed`] fires for each segment of a perpetual
///   ring that the DMA has consumed, so the CPU can refill it
///   (ESP32-C6 `OUT_EOF` with `OUT_AUTO_WRBACK=1`).
#[derive(Debug, Clone, Copy)]
pub enum DmaEvent {
    /// An oneshot chain has fully completed. Carries no payload: the
    /// `prep_desc` → `prepare_chain` → `start` flow has no submit path
    /// returning a transfer id, so there is nothing to report back here.
    /// A consumer that needs to distinguish concurrent oneshot submissions
    /// must associate them itself (e.g. via the channel index or a
    /// caller-supplied token) — the HAL deliberately does not model a
    /// `dma_cookie_t`.
    ///
    /// # Limitation
    ///
    /// `OneshotDone` **cannot distinguish concurrent oneshot submissions**
    /// on the same channel — there is no `dma_cookie_t`-style transfer id,
    /// and the callback fires the same variant for whichever chain
    /// completes. A consumer that submits two chains to one channel and
    /// needs to know *which* completed must **serialize submissions**
    /// (submit → wait for `OneshotDone` → submit next) or carry its own
    /// correlation token through external state. The HAL deliberately
    /// omits a cookie (no-alloc); this serialization requirement is the
    /// cost.
    OneshotDone,
    /// A ring segment has been consumed and may be refilled. Carries the
    /// index of the consumed segment relative to the ring base.
    SegmentConsumed(usize),
}

/// Completion callback.
///
/// Invoked in interrupt context — implementations must not sleep, block,
/// or take long. The callback receives a [`DmaEvent`] describing what
/// completed.
///
/// # Re-entrancy contract
///
/// Drivers invoke the callback **directly** from the channel's interrupt
/// service routine (single-core, no nested IRQ). Because the ISR may have
/// disabled local interrupts around the dispatch, a callback **must not**
/// re-enter the channel's own [`DmaChannel::set_callback`] /
/// [`DmaChannel::prepare_ring`] / [`DmaChannel::prepare_chain`] /
/// [`DmaChannel::start`] / other methods that take the channel's irq-save
/// lock — doing so would self-deadlock in ISR context. Consumer bookkeeping
/// (buffer-queue rotation, refilling already-consumed descriptors via
/// [`DmaChannel::refill`] which is lock-free) is the intended use.
///
/// # Single-channel callback convention
///
/// The callback is a bare `fn(DmaEvent)` — it receives **no channel
/// handle**, so a single shared `fn` cannot tell which channel fired. This
/// is tolerable because the board ISR adapter dispatches each channel's
/// interrupt through its own `DmaChanIsr` / ISR vector (ESP32-C6: separate
/// `GDMA_OUT0_ISR` / `GDMA_IN0_ISR` statics), so each channel's
/// `service_interrupt` calls the callback registered on *that* channel.
/// A consumer that shares one `fn` across multiple channels must
/// distinguish them via external state (the channel index is recoverable
/// from the ISR adapter, not from the callback payload).
///
/// If a future board routes several DMA channels through one ISR vector,
/// the portable extension is to widen the payload to `fn(usize,
/// DmaEvent)` (carrying [`DmaChannel::idx`]); that stays `no_std` /
/// no-`alloc` (still a bare `fn`, no `Box`). The current `fn(DmaEvent)`
/// shape is retained until such a board appears.
pub type DmaCallback = fn(DmaEvent);

/// Slave (peripheral) configuration.
///
/// Mirrors the Linux `struct dma_slave_config` — **minus the peripheral FIFO
/// address**: that is a SoC register concept (GD32 writes it into a DMA
/// address register; ESP32-C6 GDMA routes by an internal request line and
/// needs no software-configured FIFO address), so it does not belong in the
/// HAL struct. A SoC that needs a FIFO address carries it in its own driver
/// state, not here. Consumed by [`DmaChannel::configure`] (via the inherited
/// [`Configuration`] trait) and by the `start_*` methods to select direction
/// / peripheral / width for a transfer.
///
/// # `configure` vs `prepare_*` ownership split
///
/// The same `DmaSlaveConfig` flows through two entry points, by design:
/// - [`Configuration::configure`] (inherited via [`DmaChannel`]) burns the
///   direction / peripheral / width into the channel's *mode* registers
///   (e.g. ESP32-C6 `MEM_TRANS_EN` + `out_peri_sel` / `in_peri_sel`). This
///   is the "set the channel up for a transfer class" step.
/// - [`DmaChannel::prepare_ring`] / [`DmaChannel::prepare_chain`] *record*
///   the same `cfg` into the channel's runtime state, so the argless
///   [`DmaChannel::start`] can re-affirm the peripheral selection and kick
///   off without re-taking the config. On ESP32-C6 `start` writes
///   `set_tx_peri` again — this is an **idempotent re-affirm**, not a
///   conflict: the register write is the same value `configure` already
///   wrote, so the second write is harmless and lets `start` stay
///   argument-free (the prepared state is the source of truth).
///
/// Consumers may call either or both: a pure M2M consumer uses
/// `configure`; a ring/chain consumer uses `prepare_*` (which carries `cfg`
/// for the `start` re-affirm). Drivers must tolerate `start` without a
/// preceding `configure` on the `prepare_*` path.
#[derive(Debug, Clone, Copy)]
pub struct DmaSlaveConfig {
    /// Transfer direction.
    pub direction: DmaDirection,
    /// Transfer data width.
    pub width: DmaWidth,
    /// Peripheral request-line selector — a board-provided opaque token, see
    /// [`DmaPeriphId`].
    pub periph: DmaPeriphId,
}

impl Default for DmaSlaveConfig {
    fn default() -> Self {
        Self {
            direction: DmaDirection::MemToMem,
            width: DmaWidth::Bits8,
            periph: DmaPeriphId(0),
        }
    }
}

/// DMA channel contract.
///
/// A controller driver implements this trait for each channel type it
/// exposes — the controller itself (the `struct dma_device` analogue, owning
/// the channel pool and the `request_channel`/`release_channel` surface) is
/// [`DmaController`]. The trait inherits [`PlatPeri`] (for clock/reset gating)
/// and [`Configuration`]`<`[`DmaSlaveConfig`]`>` (for direction/peripheral
/// selection), mirroring how UART/SPI/I2C compose their capability traits.
///
/// It deliberately does **not** inherit [`crate::HasInterruptReg`]: DMA
/// interrupt types are SoC-specific bit-fields (ESP32-C6 `OutInt`/`InInt`,
/// GD32 `INTF`) and must not leak into the HAL. Instead the channel owns
/// interrupt enable/disable/service as whole-channel operations.
///
/// # The `Desc` associated type
///
/// The concrete descriptor layout is defined by the driver (ESP32-C6's
/// 12-byte linked `DmaDescriptor`, GD32's configuration snapshot), so it
/// is an associated type here. The `Copy + Default` bounds let a consumer
/// initialise a `static` descriptor array — `Default` yields an empty
/// descriptor (`next` = null, `owner` = 0) for placeholder slots.
///
/// The consumer holds descriptor storage (a `no_std` reality: rings must
/// live in `static` memory, and segment count is a consumer policy) but
/// must not touch descriptor bit-fields directly. All bit-field work
/// (owner/eof/size construction, owner-bit completion detection, register
/// address reads) is hoisted into the methods below so the `unsafe`,
/// SoC-specific detail concentrates in the driver `impl`.
pub trait DmaChannel: PlatPeri + Configuration<DmaSlaveConfig> {
    /// SoC-private descriptor type. Layout and bit-field encoding are
    /// defined by the driver crate; this layer never inspects them.
    type Desc: Copy + Default;

    /// Index of this channel within its [`DmaController`]'s pool.
    ///
    /// Drivers backed by a const-generic channel type (e.g.
    /// `Esp32c6GdmaChannel<const CH: usize>`) implement this as a trivial
    /// `CH` constant — the channel *is* its index, baked into the type at
    /// construction time, so no runtime state is consulted. This makes the
    /// acquired-channel reference a complete handle on its own: a
    /// controller's `release_channel` can recover the slot index from the
    /// channel reference alone (no separate `DmaChannelHandle` wrapper
    /// needed), which keeps the HAL surface to a single `&'static Self::Channel`
    /// — the same shape every other peripheral in the kernel already uses.
    ///
    /// # Why the trait owns this, not the controller
    ///
    /// A controller cannot recover the index from a `&'static dyn DmaChannel`
    /// by pointer comparison: distinct `static` ZST channels may coalesce to
    /// the same data address (verified — Rust merges ZST statics), so the
    /// only sound route is to ask the channel itself. Putting `idx` on the
    /// channel type makes the const-generic `<0>/<1>/<2>` carry the answer
    /// into the trait object's vtable: each monomorphization returns its own
    /// compile-time constant, and `dyn` dispatch routes to the correct one
    /// (the vtables differ even when the data pointers do not).
    fn idx(&self) -> usize;

    /// Return this channel's capability set (see [`DmaCaps`]).
    ///
    /// Consumers consult this to pick a channel matching their need
    /// (e.g. an audio sink requires [`DmaCaps::CYCLIC`]).
    fn capabilities(&self) -> DmaCaps;

    // ── Descriptor construction (bit-field work lives here) ────────

    /// Package `buf` into a single descriptor. When `eof` is true the
    /// descriptor is marked as the chain tail (triggers a total-EOF on
    /// ESP32-C6).
    ///
    /// Stage 1 of the three-stage flow: `prep_desc` (1:1 per-segment
    /// node) → [`DmaChannel::prepare_ring`] / [`DmaChannel::prepare_chain`]
    /// (build topology + record ISR-dispatch mode) → [`DmaChannel::start`]
    /// (kickoff only). Splitting node construction from topology lets the
    /// caller choose per-segment `eof` policy while the driver owns
    /// linkage, which keeps the SoC-specific link mechanism (ESP32-C6
    /// `next`-pointer ring, GD32 M0/M1 ping-pong where the ring is
    /// implicit in hardware) sealed inside the driver `impl`.
    ///
    /// Mirrors ESP32-C6 `DmaDescriptor::for_tx` / `for_rx`.
    fn prep_desc(&self, buf: &mut [u8], cfg: &DmaSlaveConfig, eof: bool) -> Result<Self::Desc>;

    // ── Topology + ISR-dispatch-mode setup (stage 2) ──────────────

    /// Build `descs` into a perpetual closed ring and arm the channel
    /// for cyclic ISR dispatch.
    ///
    /// Stage 2 of the three-stage flow. The driver:
    /// - links the descriptors into the SoC's ring representation. On
    ///   ESP32-C6 that is `descs[i].next = &descs[i+1]`,
    ///   `descs[n-1].next = &descs[0]`. On GD32 there is no linked-list
    ///   descriptor — the ring is the M0/M1 ping-pong hardware, so this
    ///   step is a no-op there;
    /// - records the ring head, segment count, and cyclic dispatch mode
    ///   into the channel's runtime state, so [`DmaChannel::service_interrupt`]
    ///   can fire [`DmaEvent::SegmentConsumed`] per consumed segment
    ///   without re-reading them;
    /// - records `cfg` (direction / peripheral / width) so the subsequent
    ///   argless [`DmaChannel::start`] can kick off without re-taking it.
    ///
    /// After this call the channel holds enough state for `start` to run.
    /// The caller still owns `descs` storage (a `no_std` reality: rings
    /// live in `static` memory) and must keep it live for the lifetime of
    /// the transfer.
    ///
    /// Mirrors the VDC/I2S audio driver's ring construction (see the
    /// "Design precedent" note in the module docs), folded together with
    /// the ISR-mode bookkeeping the old `start_ring` performed.
    ///
    /// # Default
    ///
    /// Returns [`HalError::NotSupport`](crate::err::HalError), so a
    /// controller that does *not* advertise [`DmaCaps::CYCLIC`] compiles
    /// without providing a stub — a caller that reaches this default has
    /// ignored the capability advertisement and gets a typed error rather
    /// than a link error. Mirrors the gating on
    /// [`m2m_transfer`](DmaChannel::m2m_transfer).
    fn prepare_ring(&self, _descs: &mut [Self::Desc], _cfg: &DmaSlaveConfig) -> Result<()> {
        Err(crate::err::HalError::NotSupport)
    }

    /// Build `descs` into an open chain and arm the channel for oneshot
    /// ISR dispatch.
    ///
    /// Stage 2 of the three-stage flow. The driver:
    /// - links the descriptors into the SoC's chain representation. On
    ///   ESP32-C6 that is `descs[i].next = &descs[i+1]`,
    ///   `descs[n-1].next = null`. On GD32 the single configuration
    ///   snapshot is its own chain, so this step is a no-op there;
    /// - records the chain head and oneshot dispatch mode into the
    ///   channel's runtime state, so [`DmaChannel::service_interrupt`]
    ///   can fire [`DmaEvent::OneshotDone`] once when the tail is
    ///   consumed;
    /// - records `cfg` (direction / peripheral / width) so the subsequent
    ///   argless [`DmaChannel::start`] can kick off without re-taking it.
    ///
    /// Mirrors ESP32-C6 `start_chain`'s state-setup half, folded together
    /// with the old `link_chain` linkage.
    ///
    /// # Default
    ///
    /// Returns [`HalError::NotSupport`](crate::err::HalError) — same
    /// rationale as [`prepare_ring`](DmaChannel::prepare_ring): a controller
    /// that does not serve oneshot chains need not provide a stub.
    fn prepare_chain(&self, _descs: &mut [Self::Desc], _cfg: &DmaSlaveConfig) -> Result<()> {
        Err(crate::err::HalError::NotSupport)
    }

    // ── Completion detection (hardware state — no register reads in
    //     the consumer) ──────────────────────────────────────────────

    /// Whether `desc` has been consumed by the DMA.
    ///
    /// On ESP32-C6 this tests the owner bit (`dw0[31] == 0` once
    /// `OUT_AUTO_WRBACK=1` has the DMA clear it after consumption).
    fn is_consumed(&self, desc: &Self::Desc) -> bool;

    /// Refill a consumed descriptor: reset the owner bit, optionally swap
    /// the buffer, and keep the chain linkage intact.
    ///
    /// Mirrors the VDC/I2S audio driver's existing
    /// `descs[widx] = DmaDescriptor::for_tx(new_buf, len, true)` rewrite.
    fn refill(&self, desc: &mut Self::Desc, buf: &mut [u8], eof: bool);

    /// Index of the ring segment the DMA is currently processing, relative
    /// to the ring base recorded by [`prepare_ring`](DmaChannel::prepare_ring).
    ///
    /// The driver reads its *own* stored `ring_base` / `nsegs` (written by
    /// `prepare_ring`) — the caller does not supply them. On ESP32-C6 this
    /// reads `OUT_STATE[17:0]` (the descriptor address the DMA is on),
    /// subtracts the stored `ring_base`, and divides by
    /// `size_of::<Desc>`. On GD32's M0/M1 ping-pong it returns 0/1 from the
    /// driver's own state.
    ///
    /// Returns 0 when no ring is currently armed (driver-defined: returns
    /// the stored `cyclic_last` or 0 when `cyclic_nsegs == 0`).
    ///
    /// This and [`refill`](DmaChannel::refill) are **required** (no
    /// `NotSupport` default) because their signatures carry no `Result`:
    /// `current_segment` returns `usize` and `refill` returns `()`, so a
    /// default has no honest way to report "this channel can't do cyclic."
    /// A controller that does not advertise [`DmaCaps::CYCLIC`] is still
    /// obligated to supply *some* body — returning `0` / a no-op is
    /// acceptable since a well-behaved consumer consults
    /// [`capabilities`](DmaChannel::capabilities) and never calls these on
    /// a non-cyclic channel. The true cyclic gate is the
    /// [`DmaEvent::SegmentConsumed`] callback, which only fires for an
    /// armed ring.
    fn current_segment(&self) -> usize;

    // ── Start / stop ───────────────────────────────────────────────

    /// Kick off the transfer armed by the last
    /// [`DmaChannel::prepare_ring`] or [`DmaChannel::prepare_chain`].
    ///
    /// Stage 3 of the three-stage flow. Takes no arguments: the head
    /// descriptor, direction, peripheral, and dispatch mode were all
    /// recorded by the `prepare_*` step, so `start` is a pure kickoff
    /// (≈ Linux `issue_pending`). Whether the FIFO is reset on start is
    /// driver-internal: an ESP32-C6 ring starts without a reset
    /// (glitch-free audio) while a chain starts with one; GD32 has its
    /// own M0/M1 setup. The driver reads its runtime state to pick.
    ///
    /// Must be called *after* `prepare_*` (which wrote that state) and
    /// `enable_interrupt` if the completion callback is wanted. Calling
    /// `start` without a preceding `prepare_*` is a usage error
    /// (driver-defined: the ESP32-C6 impl returns `Err(NotReady)`).
    fn start(&self) -> Result<()>;

    /// Restart the outlink after the CPU has refilled descriptors.
    ///
    /// The DMA parks at a descriptor whose owner bit is clear; refilling
    /// the owner then calling this resumes the transfer. Mirrors
    /// ESP32-C6 `restart_tx`.
    ///
    /// # Return
    ///
    /// Symmetric with [`terminate`](DmaChannel::terminate) and
    /// [`start`](DmaChannel::start): a driver that can detect the
    /// "channel not parked on a refillable descriptor" condition returns
    /// [`HalError::NotReady`](crate::err::HalError); a driver whose
    /// hardware `restart` is unconditionally a no-op when not parked may
    /// return `Ok(())` and treat the unparked case as a silent no-op (the
    /// caller is then responsible for not calling `restart` without a
    /// preceding [`refill`](DmaChannel::refill)). Returning `()` would
    /// hide this from the caller, so the trait uses `Result<()>`.
    fn restart(&self) -> Result<()>;

    /// Terminate all activity on this channel: break the ring, wait for
    /// total-EOF, reset the FSM. Mirrors the VDC/I2S `drain_and_stop` plus
    /// ESP32-C6 `reset_tx`/`reset_rx`.
    fn terminate(&self) -> Result<()>;

    // ── Callback registration (replaces polling) ───────────────────

    /// Register the completion callback.
    ///
    /// - oneshot chains: fires [`DmaEvent::OneshotDone`] once.
    /// - perpetual rings: fires [`DmaEvent::SegmentConsumed`] per
    ///   consumed segment.
    fn set_callback(&self, cb: DmaCallback);

    /// Enable the channel's completion interrupt (write the `ENA`
    /// register). Which bits get set is driver-internal.
    fn enable_interrupt(&self);

    /// Disable the channel's completion interrupt.
    fn disable_interrupt(&self);

    /// Interrupt service entry point: read raw status, clear flags,
    /// dispatch the callback. Called from the board's ISR adapter.
    ///
    /// SoC differences are sealed inside the driver `impl`.
    fn service_interrupt(&self);

    /// Copy `src` to `dst` via the DMA engine, blocking until completion.
    ///
    /// This is the memory-to-memory (memcpy) entry point — it corresponds
    /// to Linux's `device_prep_dma_memcpy` op, folded onto the same
    /// `dma_device` as the slave prep callbacks rather than living in a
    /// separate trait (the slave outlink/inlink flow modeled by
    /// [`prepare_chain`](DmaChannel::prepare_chain) /
    /// [`prepare_ring`](DmaChannel::prepare_ring) /
    /// [`start`](DmaChannel::start) cannot express the M2M case on its
    /// own: M2M needs the outlink and inlink mounted *together* plus the
    /// TX→RX FIFO bridge, with completion observed on the RX side as an
    /// RX-side EOF). A client that needs a pure RAM-to-RAM copy consults
    /// [`DmaCaps::MEMCPY`] first, then calls this method.
    ///
    /// # Completion
    ///
    /// Unlike the slave path, M2M completion is observed on the receive
    /// side: the source descriptor's EOF marker propagates through the M2M
    /// bridge to an RX-side EOF (ESP32-C6 `IN_SUC_EOF`). Implementations
    /// must wait for that condition synchronously — this is a blocking,
    /// poll-style call, not a callback-based one.
    ///
    /// # Interrupt-driven M2M (status)
    ///
    /// This trait models **only** the poll-style M2M path. Interrupt-driven
    /// M2M completion was needed by `/dev/dma_controller`'s IRQ path and is
    /// currently realized as a **driver-specific inherent method**
    /// (`Esp32c6GdmaChannel::m2m_transfer_irq`) that bypasses the portable
    /// `dyn DmaChannel` facade — the consumer names the concrete SoC type.
    /// That escape hatch exists because the IRQ path depends on board ISR
    /// wiring. A second SoC's IRQ-M2M path has no portable trait entry
    /// point today; if a second SoC needs it, promote `m2m_transfer_irq`
    /// onto this trait with a `NotSupport` default (mirroring how this
    /// `m2m_transfer` method itself is gated) rather than adding another
    /// inherent method. Until then, consumers wanting portable M2M get the
    /// poll path here; the IRQ path is ESP32-C6-specific by design.
    ///
    /// # Default
    ///
    /// The default returns [`HalError::NotSupport`](crate::err::HalError),
    /// so slave-only controllers (those that do *not* advertise
    /// [`DmaCaps::MEMCPY`]) compile without providing a stub.
    ///
    /// # Re-entrancy
    ///
    /// Must not be called re-entrantly on the same channel: it touches
    /// the channel's outlink/inlink and M2M-bridge registers without
    /// external serialization.
    ///
    /// # Object safety / portable dispatch
    ///
    /// This method takes `&self` (no `Self: Sized` bound) so it dispatches
    /// through `dyn DmaChannel`: a board-agnostic consumer acquires a channel
    /// via [`DmaController::request_channel`] — which returns a `&'static
    /// dyn DmaChannel<Desc = .., Target = ..>` — and calls `m2m_transfer` on
    /// that reference, never naming the concrete driver channel type. This is
    /// the portable M2M entry point (mirrors how Linux's
    /// `device_prep_dma_memcpy` is reached through `dmaengine` rather than a
    /// per-vendor symbol); see `/dev/dma_controller` for the in-kernel consumer.
    fn m2m_transfer(&self, src: &mut [u8], dst: &mut [u8]) -> crate::err::Result<()> {
        let _ = (self, src, dst);
        Err(crate::err::HalError::NotSupport)
    }
}

/// Hardware-independent DMA controller contract.
///
/// A controller owns a pool of [`DmaChannel`]s and is the unit a board
/// registers as a singleton via `define_peripheral!` (the "DMA device"
/// surface). It owns: block-level init (reuses [`PlatPeri`] via the board's
/// peripheral definition), channel enumeration, and the
/// `request_channel`/`release_channel` facade that lets a consumer acquire
/// a channel by capability rather than by hardcoded name.
///
/// `DmaController` deliberately does **not** inherit [`DmaChannel`]: a
/// controller is not a channel and cannot supply `type Desc` /
/// `prep_desc` / `start`. This split finally separates the controller role
/// (≈ Linux `struct dma_device`) from the per-channel role (`struct dma_chan`)
/// that [`DmaChannel`] models.
///
/// # `no_std` / no-`alloc`
///
/// The HAL crate is `#![no_std]` without `alloc`, so a controller cannot
/// hand out `Arc<dyn DmaChannel>`. Instead [`DmaController::channel`]
/// returns `&'static Self::Channel` — sound because channels are ZST
/// singletons the board instantiates statically; the controller does not own
/// or allocate them, it only hands out references to pre-existing statics.
/// Exclusivity is enforced by the driver's `release_channel` against its own
/// `static` state (the HAL trait only defines the contract; the default
/// [`DmaController::request_channel`] does no exclusivity tracking).
///
/// # The `Channel` associated type
///
/// `DmaChannel` carries associated types (`Desc`, and `Target` via
/// [`Configuration`](crate::Configuration)), so a bare `dyn DmaChannel` is
/// not a complete type — the driver must pin them. The trait therefore
/// exposes the channel element as an opaque `Self::Channel: DmaChannel +
/// ?Sized`. Each driver supplies one concrete choice: either a concrete
/// channel type, or — to abstract away per-channel const generics like
/// ESP32-C6's `<0>/<1>/<2>` — a `dyn DmaChannel<Desc = .., Target = ..>`
/// constructed at the driver boundary (where the descriptor type is in
/// scope and may be named).
pub trait DmaController: PlatPeri {
    /// The channel element type this controller hands out. Concrete for a
    /// single-channel controller, or `dyn DmaChannel<Desc = D, Target = T>`
    /// for a multi-channel controller whose channels share a descriptor
    /// layout but differ by index. `?Sized` so `dyn` is admissible.
    type Channel: DmaChannel + ?Sized;

    /// Number of channels this controller exposes (ESP32-C6 GDMA: 3).
    fn num_channels(&self) -> usize;

    /// Borrow channel `idx` as a `&'static Self::Channel`.
    ///
    /// Returns `None` for out-of-range `idx`. The `'static` lifetime is
    /// sound because channels are ZST singletons the board instantiates —
    /// the controller does not own or allocate them, it only hands out
    /// references to pre-existing statics. This keeps the HAL `no_std` /
    /// no-`alloc`: no `Arc`, no heap.
    fn channel(&self, idx: usize) -> Option<&'static Self::Channel>;

    /// Union of every channel's [`DmaCaps`] — aggregate advertisement.
    ///
    /// Consumers consult this to decide whether the controller can serve a
    /// given transfer type at all before calling
    /// [`request_channel`](DmaController::request_channel).
    fn controller_caps(&self) -> DmaCaps {
        let mut caps = DmaCaps::EMPTY;
        let mut i = 0;
        while i < self.num_channels() {
            if let Some(ch) = self.channel(i) {
                caps = caps.union(ch.capabilities());
            }
            i += 1;
        }
        caps
    }

    /// Lowest-indexed channel whose capabilities contain `want`.
    ///
    /// Mirrors Linux `dma_cap_mask` + `dma_get_slave_channel`: a consumer
    /// asks for a capability set and the controller picks a suitable channel.
    fn find_channel(&self, want: DmaCaps) -> Option<usize> {
        let mut i = 0;
        while i < self.num_channels() {
            if let Some(ch) = self.channel(i) {
                if ch.capabilities().contains(want) {
                    return Some(i);
                }
            }
            i += 1;
        }
        None
    }

    /// Request a channel matching `want` for exclusive use.
    ///
    /// Returns a `&'static Self::Channel` — the channel reference *is* the
    /// handle: the consumer drives every channel operation through the
    /// [`DmaChannel`] trait methods on the returned reference, and the
    /// controller's `release_channel` recovers the slot index via
    /// [`DmaChannel::idx`] (a compile-time constant for a const-generic
    /// channel type). No separate `DmaChannelHandle` wrapper.
    ///
    /// # Exclusivity is mandatory
    ///
    /// The HAL has no heap/Mutex to track ownership, so exclusivity *must*
    /// be a driver responsibility. The default impl therefore **refuses to
    /// hand out a channel** — it returns [`HalError::NotSupport`]. A driver
    /// that did not override this would otherwise let two consumers
    /// silently acquire the same channel and corrupt each other's
    /// transfers. Drivers override this to walk their channel pool with a
    /// busy-tracker (use the [`claim_channel`] helper against a `static
    /// AtomicUsize`), returning the lowest-indexed free channel whose
    /// [`DmaChannel::capabilities`] contain `want`; they return
    /// [`HalError::NotSupport`] when no channel matches the capability and
    /// [`HalError::Busy`] when every matching channel is checked out — see
    /// `Esp32c6Gdma::request_channel` for the reference.
    ///
    /// # Why the override does not call `find_channel`
    ///
    /// The default [`find_channel`](DmaController::find_channel) walks the
    /// pool checking *only* capabilities. A driver override that called it
    /// and then looped over the result to claim exclusivity would either
    /// pin a specific channel before the busy-tracker test (losing the
    /// "lowest free" property when that channel is checked out) or
    /// re-walk the pool (double traversal). The reference override
    /// therefore re-walks the pool itself, interleaving the capability
    /// check with [`claim_channel`] so the first *free* matching channel
    /// is taken in one pass. The capability-only walk in `find_channel`
    /// is kept for callers that want a recommendation without claiming
    /// (it does not consult the busy tracker).
    fn request_channel(&self, _want: DmaCaps) -> Result<&'static Self::Channel> {
        // Mandatory-override default: see the doc above.
        Err(crate::err::HalError::NotSupport)
    }

    /// Release a previously-requested channel.
    ///
    /// The default is a no-op; drivers override to clear their busy tracker
    /// (and reset the channel FSM so the next requester gets a clean state).
    /// The consumer must call this explicitly — there is no `Drop` side-effect,
    /// matching the kernel's static-singleton convention for peripherals. The
    /// channel reference is `Copy` (a `&'static` pointer) so passing it back
    /// by value is cheap.
    fn release_channel(&self, _channel: &'static Self::Channel) {}
}

// ── Exclusivity helper (opt-in for controllers) ────────────────────────────

/// Atomically claim channel `i` from a driver-owned busy-tracker.
///
/// `busy` is a bitmap the driver keeps in a `static AtomicUsize`; bit `i`
/// tracks whether channel `i` is checked out. Returns `true` iff the bit
/// was previously clear (i.e. the channel was free and is now ours).
///
/// This is the helper the default [`DmaController::request_channel`]
/// deliberately does *not* call — exclusivity is a driver responsibility,
/// so the driver overrides `request_channel` and uses this against its own
/// `static AtomicUsize` (mirrors the ESP32-C6 reference implementation).
/// Using `fetch_or` rather than `compare_exchange(0, bit)` is load-bearing:
/// the latter only succeeds when the *entire* bitmap is zero, which would
/// collapse a multi-channel pool to "at most one channel outstanding".
pub fn claim_channel(busy: &core::sync::atomic::AtomicUsize, i: usize) -> bool {
    let bit = 1usize << i;
    busy.fetch_or(bit, core::sync::atomic::Ordering::AcqRel) & bit == 0
}

/// Release channel `i` previously claimed via [`claim_channel`].
///
/// Clears bit `i` with `Release` ordering so any FSM reset the driver
/// performed in its `release_channel` override is published before the slot
/// becomes re-acquirable.
pub fn release_channel_bit(busy: &core::sync::atomic::AtomicUsize, i: usize) {
    let bit = 1usize << i;
    busy.fetch_and(!bit, core::sync::atomic::Ordering::Release);
}
