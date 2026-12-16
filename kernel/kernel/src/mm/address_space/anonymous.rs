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

//! Demand-zero user data pages.

use super::{AddressSpace, AddressSpaceState, PageEntry, Vma};
use crate::{
    arch::mmu::flush_tlb_all_inner_shareable,
    error,
    mm::{
        page_fault::{FaultAccess, PageFaultInfo, PageFaultKind, UserFaultError},
        paging::{mapper::FrameInit, FrameAllocator, PageFormat},
        CachePolicy, MemAttribute, MemFlags, MemType, VirtualAddress, MAX_USERSPACE_VADDR,
    },
};
use alloc::vec::Vec;

impl AddressSpace {
    /// Reserve page-aligned private user data. Backing is allocated on first access
    /// and remains owned by the address space until destruction.
    pub fn reserve_anonymous(
        &self,
        start: usize,
        end: usize,
        flags: MemFlags,
    ) -> Result<Vma, error::Error> {
        let allowed = MemFlags::USER | MemFlags::READ | MemFlags::WRITE | MemFlags::EXECUTE;
        if !start.is_multiple_of(PageEntry::PAGE_SIZE)
            || !end.is_multiple_of(PageEntry::PAGE_SIZE)
            || !flags.contains(MemFlags::USER)
            || flags.bits() & !allowed.bits() != 0
            || flags.contains(MemFlags::WRITE | MemFlags::EXECUTE)
        {
            return Err(error::code::EINVAL);
        }
        let mut vma = Vma::new(start, end, flags)?;
        vma.anonymous = true;
        self.insert(vma)?;
        Ok(vma)
    }

    /// Atomically reserve a private anonymous mapping near the top of the user
    /// address space, leaving the low image and heap area available.
    pub fn reserve_anonymous_auto(
        &self,
        len: usize,
        flags: MemFlags,
    ) -> Result<usize, error::Error> {
        validate_anonymous_flags(flags)?;
        let page = PageEntry::PAGE_SIZE;
        if len == 0 || !len.is_multiple_of(page) {
            return Err(error::code::EINVAL);
        }
        let mut state = self.state.irqsave_lock();
        let start = state
            .find_free_range_high(self.mmap_min, self.user_end(), len, page)
            .ok_or(error::code::ENOMEM)?;
        let end = start.checked_add(len).ok_or(error::code::ENOMEM)?;
        self.validate_range(start, end)?;
        let mut vma = Vma::new(start, end, flags)?;
        vma.anonymous = true;
        state.vmas.insert(start, vma);
        Ok(start)
    }

    /// Reserve an exact anonymous range, optionally replacing anonymous VMAs.
    /// The check, unmap and insertion run under one address-space lock.
    pub fn reserve_anonymous_fixed(
        &self,
        start: usize,
        len: usize,
        flags: MemFlags,
        replace: bool,
    ) -> Result<(), error::Error> {
        validate_anonymous_flags(flags)?;
        let page = PageEntry::PAGE_SIZE;
        if len == 0 || !start.is_multiple_of(page) || !len.is_multiple_of(page) {
            return Err(error::code::EINVAL);
        }
        let end = start.checked_add(len).ok_or(error::code::EINVAL)?;
        self.validate_range(start, end)?;
        let mut state = self.state.irqsave_lock();
        if replace {
            state.unmap_anonymous(start, len)?;
        } else if AddressSpace::overlaps(&state.vmas, start, end) {
            return Err(error::code::EEXIST);
        }
        let mut vma = Vma::new(start, end, flags)?;
        vma.anonymous = true;
        state.vmas.insert(start, vma);
        Ok(())
    }

    /// Initialize the process break at the first page after the loaded image.
    pub fn initialize_brk(&self, image_end: usize) -> Result<(), error::Error> {
        let page = PageEntry::PAGE_SIZE;
        let start = image_end.checked_add(page - 1).ok_or(error::code::EINVAL)? & !(page - 1);
        if start == 0 || start >= self.user_end() {
            return Err(error::code::EINVAL);
        }
        let mut state = self.state.irqsave_lock();
        if state.heap_start != 0 || AddressSpace::overlaps(&state.vmas, start, start + page) {
            return Err(error::code::EEXIST);
        }
        state.heap_start = start;
        state.heap_break = start;
        Ok(())
    }

    /// Linux `brk`: return the resulting break, or the old break on failure.
    pub fn set_brk(&self, requested: usize) -> usize {
        self.state.irqsave_lock().set_brk(requested)
    }

    /// Unmap a page-aligned interval occupied only by anonymous mappings.
    /// Holes are ignored. Loaded image and managed stack mappings are protected.
    pub fn unmap_anonymous(&self, start: usize, len: usize) -> Result<(), error::Error> {
        self.state.irqsave_lock().unmap_anonymous(start, len)
    }

    /// Linux `mprotect`: apply `flags` to the already-backed pages of
    /// `[start, start + len)` and record them for every page backed later.
    /// Bytes are rounded up to whole pages, like Linux.
    ///
    /// The range must be mapped at its boundaries; holes inside it are
    /// rejected with [`ENOMEM`](error::code::ENOMEM). The heap, the managed
    /// stack and loaded-image VMAs keep their metadata: the range may only be
    /// contained in the heap, and an image VMA is reprotected page by page
    /// because its pages are described by the ELF protection level. A
    /// write-granting call detaches fork-shared pages.
    ///
    /// A partial leaf failure leaves the VMA metadata untouched but cannot undo
    /// leaves already reprotected. The failure is detected before any metadata is
    /// rewritten, so the call reports the error alone.
    pub fn mprotect(&self, start: usize, len: usize, flags: MemFlags) -> Result<(), error::Error> {
        self.state.irqsave_lock().mprotect(start, len, flags)
    }

    /// Eagerly back an anonymous mapping and copy an initial byte image into it.
    /// Used for private file mappings until a shared page cache is available.
    pub fn populate_anonymous(
        &self,
        start: usize,
        len: usize,
        data: &[u8],
    ) -> Result<(), error::Error> {
        self.state
            .irqsave_lock()
            .populate_anonymous(start, len, data)
    }

    pub(crate) fn resolve_page_fault(&self, fault: &PageFaultInfo) -> Result<(), UserFaultError> {
        self.state.irqsave_lock().resolve_page_fault(fault)
    }

    /// Copy `src` into the user range starting at `destination`, holding the
    /// address-space lock once for the whole transfer.
    ///
    /// Returns the number of bytes delivered. Once a prefix has been delivered
    /// a later failure reports that prefix as `Ok`, so a `read` whose buffer
    /// goes bad half way returns what was already copied.
    pub(crate) fn copy_to_user(
        &self,
        destination: usize,
        src: &[u8],
    ) -> Result<usize, UserFaultError> {
        self.state.irqsave_lock().copy_to_user(destination, src)
    }

    pub(crate) fn copy_from_user(
        &self,
        source: usize,
        dst: &mut [u8],
    ) -> Result<usize, UserFaultError> {
        // Empty transfers need no page-table access or address-space lock.
        if dst.is_empty() {
            return Ok(0);
        }
        self.state.irqsave_lock().copy_from_user(source, dst)
    }
}

fn validate_anonymous_flags(flags: MemFlags) -> Result<(), error::Error> {
    let allowed = MemFlags::USER | MemFlags::READ | MemFlags::WRITE | MemFlags::EXECUTE;
    if !flags.contains(MemFlags::USER)
        || flags.bits() & !allowed.bits() != 0
        || flags.contains(MemFlags::WRITE | MemFlags::EXECUTE)
    {
        return Err(error::code::EINVAL);
    }
    Ok(())
}

fn attributes(flags: MemFlags) -> MemAttribute {
    MemAttribute {
        flags,
        memory_type: MemType::Normal(CachePolicy::WriteBack),
    }
}

/// Report a failed transfer that already delivered a prefix as a short copy,
/// matching the `read` contract of returning what reached the user buffer.
fn delivered(copied: usize, reason: UserFaultError) -> Result<usize, UserFaultError> {
    if copied > 0 {
        Ok(copied)
    } else {
        Err(reason)
    }
}

impl<F: FrameAllocator> AddressSpaceState<F> {
    /// Detach a shared page before writing through either its user mapping or
    /// the kernel's direct mapping. The caller holds the address-space lock.
    pub(super) fn make_page_private(
        &mut self,
        base: usize,
        flags: MemFlags,
    ) -> Result<bool, error::Error> {
        if !self.cow_pages.contains(&base) {
            return Ok(false);
        }
        unsafe {
            self.mapper.copy_on_write(
                VirtualAddress::new(base),
                attributes(flags),
                flush_tlb_all_inner_shareable,
            )
        }
        .map_err(|_| error::code::ENOMEM)?;
        self.cow_pages.retain(|&cow| cow != base);
        Ok(true)
    }

    /// Copy `src` into the user range starting at `destination`, one page at a
    /// time. The caller holds the address-space lock and must not call back into
    /// any [`AddressSpace`] wrapper while it does.
    ///
    /// The user pointer is never dereferenced: every page is validated against
    /// the VMAs, backed on demand, detached from a fork peer and then written
    /// through the kernel's direct mapping of its frame. A bad pointer
    /// therefore yields [`UserFaultError::Unmapped`] instead of a kernel fault.
    pub(super) fn copy_to_user(
        &mut self,
        destination: usize,
        src: &[u8],
    ) -> Result<usize, UserFaultError> {
        let page = PageEntry::PAGE_SIZE;
        if destination.checked_add(src.len()).is_none() {
            return Err(UserFaultError::Unmapped);
        }
        let mut copied = 0;
        while copied < src.len() {
            let cursor = destination + copied;
            let base = cursor & !(page - 1);
            if base > MAX_USERSPACE_VADDR {
                return delivered(copied, UserFaultError::Unmapped);
            }
            let Some(vma) = self
                .vmas
                .range(..=cursor)
                .next_back()
                .map(|(_, vma)| *vma)
                .filter(|vma| vma.contains(cursor))
            else {
                return delivered(copied, UserFaultError::Unmapped);
            };
            if !vma.flags().contains(MemFlags::USER | MemFlags::WRITE) {
                return delivered(copied, UserFaultError::AccessDenied);
            }
            // Probe first: a mapped image page is already backed, yet
            // `resolve_page_fault` reports it as unsupported.
            if self.mapper.translate(base).is_none() {
                let fault = PageFaultInfo {
                    fault_address: Some(VirtualAddress::new(base)),
                    kind: Some(PageFaultKind::Translation),
                    access: FaultAccess::Write,
                    level: None,
                };
                if let Err(reason) = self.resolve_page_fault(&fault) {
                    return delivered(copied, reason);
                }
            }
            // Every page of a writable VMA is shared after a fork, so detach
            // unconditionally. The new leaf must be readable to be writable.
            if self
                .make_page_private(base, vma.flags() | MemFlags::READ)
                .is_err()
            {
                return delivered(copied, UserFaultError::OutOfMemory);
            }
            // Detaching replaces the frame, so translate the page again.
            let Some(physical) = self.mapper.translate(cursor) else {
                return delivered(copied, UserFaultError::Unmapped);
            };
            let chunk = (page - (cursor - base)).min(src.len() - copied);
            let target = crate::mm::kernel_phys_to_virt(physical).into_raw() as *mut u8;
            unsafe { core::ptr::copy(src.as_ptr().add(copied), target, chunk) };
            copied += chunk;
        }
        Ok(copied)
    }

    /// Copy bytes from the user range starting at `source` into `dst`, one page
    /// at a time. The caller holds the address-space lock and must not call back
    /// into any [`AddressSpace`] wrapper while it does.
    ///
    /// The user pointer is never dereferenced: every page is validated against
    /// the VMAs, backed on demand and read through the kernel's direct mapping
    /// of its frame. Reading never detaches a fork-shared page.
    pub(super) fn copy_from_user(
        &mut self,
        source: usize,
        dst: &mut [u8],
    ) -> Result<usize, UserFaultError> {
        let page = PageEntry::PAGE_SIZE;
        if source.checked_add(dst.len()).is_none() {
            return Err(UserFaultError::Unmapped);
        }
        let mut copied = 0;
        while copied < dst.len() {
            let cursor = source + copied;
            let base = cursor & !(page - 1);
            if base > MAX_USERSPACE_VADDR {
                return delivered(copied, UserFaultError::Unmapped);
            }
            let Some(vma) = self
                .vmas
                .range(..=cursor)
                .next_back()
                .map(|(_, vma)| *vma)
                .filter(|vma| vma.contains(cursor))
            else {
                return delivered(copied, UserFaultError::Unmapped);
            };
            if !vma.flags().contains(MemFlags::USER | MemFlags::READ) {
                return delivered(copied, UserFaultError::AccessDenied);
            }
            // Probe first: a mapped image page is already backed, yet
            // `resolve_page_fault` reports it as unsupported.
            if self.mapper.translate(base).is_none() {
                let fault = PageFaultInfo {
                    fault_address: Some(VirtualAddress::new(base)),
                    kind: Some(PageFaultKind::Translation),
                    access: FaultAccess::Read,
                    level: None,
                };
                if let Err(reason) = self.resolve_page_fault(&fault) {
                    return delivered(copied, reason);
                }
            }
            let Some(physical) = self.mapper.translate(cursor) else {
                return delivered(copied, UserFaultError::Unmapped);
            };
            let chunk = (page - (cursor - base)).min(dst.len() - copied);
            let source = crate::mm::kernel_phys_to_virt(physical).into_raw() as *const u8;
            unsafe { core::ptr::copy(source, dst.as_mut_ptr().add(copied), chunk) };
            copied += chunk;
        }
        Ok(copied)
    }

    fn populate_anonymous(
        &mut self,
        start: usize,
        len: usize,
        data: &[u8],
    ) -> Result<(), error::Error> {
        let page = PageEntry::PAGE_SIZE;
        let end = start.checked_add(len).ok_or(error::code::EINVAL)?;
        if len == 0 || !start.is_multiple_of(page) || !len.is_multiple_of(page) || data.len() > len
        {
            return Err(error::code::EINVAL);
        }
        let vma = self
            .vmas
            .range(..=start)
            .next_back()
            .map(|(_, vma)| *vma)
            .filter(|vma| vma.anonymous && vma.start() <= start && vma.end() >= end)
            .ok_or(error::code::EINVAL)?;
        let count = len / page;
        self.anonymous_pages
            .try_reserve(count)
            .map_err(|_| error::code::ENOMEM)?;
        for addr in (start..end).step_by(page) {
            if self.mapper.translate(addr).is_none() {
                unsafe {
                    self.mapper.map_owned_range(
                        VirtualAddress::new(addr),
                        page,
                        attributes(vma.flags()),
                        FrameInit::Zeroed,
                        flush_tlb_all_inner_shareable,
                    )
                }
                .map_err(|_| error::code::ENOMEM)?;
                self.anonymous_pages.push(addr);
            }
        }
        let mut copied = 0;
        while copied < data.len() {
            let va = start + copied;
            let chunk = (page - va % page).min(data.len() - copied);
            let physical = self.mapper.translate(va).expect("populated anonymous page");
            let destination = crate::mm::kernel_phys_to_virt(physical).into_raw() as *mut u8;
            unsafe {
                core::ptr::copy_nonoverlapping(data.as_ptr().add(copied), destination, chunk)
            };
            copied += chunk;
        }
        Ok(())
    }

    fn set_brk(&mut self, requested: usize) -> usize {
        let old = self.heap_break;
        if requested == 0 || self.heap_start == 0 || requested == old {
            return old;
        }
        let page = PageEntry::PAGE_SIZE;
        let Some(new_end) = requested.checked_add(page - 1).map(|v| v & !(page - 1)) else {
            return old;
        };
        let old_end = old.checked_add(page - 1).map(|v| v & !(page - 1));
        let Some(old_end) = old_end else {
            return old;
        };
        if requested < self.heap_start || new_end > MAX_USERSPACE_VADDR.saturating_add(1) {
            return old;
        }
        if new_end > old_end {
            let overlaps_next = self
                .vmas
                .range(self.heap_start..new_end)
                .any(|(&start, vma)| start != self.heap_start && vma.start() < new_end);
            if overlaps_next {
                return old;
            }
            if let Some(vma) = self.vmas.get(&self.heap_start) {
                if !vma.anonymous || vma.end() != old_end {
                    return old;
                }
                if self
                    .vmas
                    .get_mut(&self.heap_start)
                    .unwrap()
                    .set_end(new_end)
                    .is_err()
                {
                    return old;
                }
            } else if new_end > self.heap_start {
                let Ok(mut vma) = Vma::new(
                    self.heap_start,
                    new_end,
                    MemFlags::USER | MemFlags::READ | MemFlags::WRITE,
                ) else {
                    return old;
                };
                vma.anonymous = true;
                self.vmas.insert(self.heap_start, vma);
            }
        } else if new_end < old_end {
            if !requested.is_multiple_of(page) {
                let base = requested & !(page - 1);
                if let Some(physical) = self.mapper.translate(base) {
                    let tail = page - (requested - base);
                    let ptr = crate::mm::kernel_phys_to_virt(physical).into_raw() as *mut u8;
                    unsafe { ptr.add(requested - base).write_bytes(0, tail) };
                }
            }
            let mut index = 0;
            while index < self.anonymous_pages.len() {
                let addr = self.anonymous_pages[index];
                if addr >= new_end && addr < old_end {
                    unsafe {
                        self.mapper.release_owned_range(
                            VirtualAddress::new(addr),
                            page,
                            flush_tlb_all_inner_shareable,
                        )
                    };
                    self.anonymous_pages.remove(index);
                    self.cow_pages.retain(|&cow| cow != addr);
                } else {
                    index += 1;
                }
            }
            if new_end == self.heap_start {
                self.vmas.remove(&self.heap_start);
            } else if let Some(vma) = self.vmas.get_mut(&self.heap_start) {
                vma.set_end(new_end)
                    .expect("the retained break interval is nonempty");
            }
        }
        self.heap_break = requested;
        requested
    }

    fn unmap_anonymous(&mut self, start: usize, len: usize) -> Result<(), error::Error> {
        let page = PageEntry::PAGE_SIZE;
        if len == 0 || !start.is_multiple_of(page) {
            return Err(error::code::EINVAL);
        }
        let rounded = len.checked_add(page - 1).ok_or(error::code::EINVAL)? & !(page - 1);
        let end = start.checked_add(rounded).ok_or(error::code::EINVAL)?;
        if start > MAX_USERSPACE_VADDR || end > MAX_USERSPACE_VADDR + 1 {
            return Err(error::code::EINVAL);
        }
        if self.heap_start != 0 {
            let heap_end = self
                .heap_break
                .checked_add(page - 1)
                .ok_or(error::code::EINVAL)?
                & !(page - 1);
            if start < heap_end && end > self.heap_start {
                return Err(error::code::EINVAL);
            }
        }
        let overlap_count = self
            .vmas
            .range(..end)
            .filter(|(_, vma)| vma.end() > start)
            .count();
        let mut overlaps = Vec::new();
        overlaps
            .try_reserve(overlap_count)
            .map_err(|_| error::code::ENOMEM)?;
        overlaps.extend(
            self.vmas
                .range(..end)
                .filter_map(|(&vstart, &vma)| (vma.end() > start).then_some((vstart, vma))),
        );
        if overlaps.iter().any(|(vstart, vma)| {
            !vma.anonymous
                || self.user_stack.is_some_and(|layout| {
                    *vstart == layout.guard_start() || *vstart == layout.bottom()
                })
        }) {
            return Err(error::code::EINVAL);
        }
        let mut index = 0;
        while index < self.anonymous_pages.len() {
            let addr = self.anonymous_pages[index];
            if addr >= start && addr < end {
                unsafe {
                    self.mapper.release_owned_range(
                        VirtualAddress::new(addr),
                        page,
                        flush_tlb_all_inner_shareable,
                    )
                };
                self.anonymous_pages.remove(index);
                self.cow_pages.retain(|&cow| cow != addr);
            } else {
                index += 1;
            }
        }
        for (vstart, vma) in overlaps {
            self.vmas.remove(&vstart);
            if vma.start() < start {
                let mut left = vma;
                left.set_end(start)?;
                self.vmas.insert(left.start(), left);
            }
            if vma.end() > end {
                let mut right = Vma::new(end, vma.end(), vma.flags())?;
                right.anonymous = true;
                self.vmas.insert(end, right);
            }
        }
        Ok(())
    }

    fn mprotect(&mut self, start: usize, len: usize, flags: MemFlags) -> Result<(), error::Error> {
        let page = PageEntry::PAGE_SIZE;
        if !start.is_multiple_of(page) {
            return Err(error::code::EINVAL);
        }
        if len == 0 {
            return Ok(());
        }
        let rounded = len.checked_add(page - 1).ok_or(error::code::ENOMEM)? & !(page - 1);
        let end = start.checked_add(rounded).ok_or(error::code::ENOMEM)?;
        if start > MAX_USERSPACE_VADDR || end > MAX_USERSPACE_VADDR + 1 {
            return Err(error::code::ENOMEM);
        }
        validate_anonymous_flags(flags)?;
        // The heap VMA must keep ending exactly at the rounded break so that
        // `set_brk` can grow or shrink it. Allow only a range that contains it
        // whole; a partial overlap is rejected.
        if self.heap_start != 0 {
            let heap_end = self
                .heap_break
                .checked_add(page - 1)
                .ok_or(error::code::EINVAL)?
                & !(page - 1);
            if start < heap_end
                && end > self.heap_start
                && !(start <= self.heap_start && end >= heap_end)
            {
                return Err(error::code::EINVAL);
            }
        }
        // Snapshot the affected VMAs: the page pass below mutates the mapper
        // and the COW ledger, and the metadata is rewritten last.
        let overlap_count = self
            .vmas
            .range(..end)
            .filter(|(_, vma)| vma.end() > start)
            .count();
        let mut overlaps = Vec::new();
        overlaps
            .try_reserve(overlap_count)
            .map_err(|_| error::code::ENOMEM)?;
        overlaps.extend(
            self.vmas
                .range(..end)
                .filter_map(|(&vstart, &vma)| (vma.end() > start).then_some((vstart, vma))),
        );
        // The managed stack and its guard are not mprotectable: the guard has to
        // stay inaccessible and the stack has to keep its exact `[bottom, top)`
        // span for `duplicate_from`.
        if overlaps.iter().any(|(vstart, _)| {
            self.user_stack
                .is_some_and(|layout| *vstart == layout.guard_start() || *vstart == layout.bottom())
        }) {
            return Err(error::code::EINVAL);
        }
        // The range must be mapped at both ends with no hole in between; Linux
        // reports an unmapped range as ENOMEM.
        let mut covered = start;
        for (_, vma) in &overlaps {
            if vma.start() > covered {
                return Err(error::code::ENOMEM);
            }
            covered = covered.max(vma.end());
        }
        if covered < end {
            return Err(error::code::ENOMEM);
        }
        let mut overlap_index = 0;
        for va in (start..end).step_by(page) {
            while overlaps
                .get(overlap_index)
                .is_some_and(|(_, vma)| vma.end() <= va)
            {
                overlap_index += 1;
            }
            let Some((_, vma)) = overlaps.get(overlap_index) else {
                break;
            };
            debug_assert!(vma.contains(va));
            let old_flags = vma.flags();
            // Backing is decided without the valid bit: a page retired by an
            // earlier `PROT_NONE` still owns its frame and must be touched.
            if !self.mapper.has_backing(va) {
                continue;
            }
            let detach = flags.contains(MemFlags::WRITE)
                && (self.cow_pages.contains(&va) || !old_flags.contains(MemFlags::WRITE));
            let result = if detach {
                // `copy_on_write` replaces a valid leaf, so restore a readable
                // descriptor for a page previously retired to a bare PFN.
                let restored = if self.mapper.translate(va).is_some() {
                    Ok(())
                } else {
                    unsafe {
                        self.mapper.reprotect_range(
                            VirtualAddress::new(va),
                            page,
                            attributes((old_flags | MemFlags::READ) & !MemFlags::WRITE),
                            flush_tlb_all_inner_shareable,
                        )
                    }
                };
                match restored {
                    Ok(()) => {
                        let result = unsafe {
                            self.mapper.copy_on_write(
                                VirtualAddress::new(va),
                                attributes(flags),
                                flush_tlb_all_inner_shareable,
                            )
                        };
                        if result.is_ok() {
                            self.cow_pages.retain(|&cow| cow != va);
                        }
                        result
                    }
                    Err(reason) => Err(reason),
                }
            } else {
                unsafe {
                    self.mapper.reprotect_range(
                        VirtualAddress::new(va),
                        page,
                        attributes(flags),
                        flush_tlb_all_inner_shareable,
                    )
                }
            };
            if let Err(reason) = result {
                log::warn!("mprotect failed for {va:#x}: {reason:?}");
                return Err(error::code::ENOMEM);
            }
        }
        // Record the new permissions for pages backed later. Image VMAs keep
        // their metadata: their pages are described by the ELF protection
        // level and `protect_image` only reprotects pages.
        for (vstart, vma) in overlaps {
            if !vma.anonymous {
                continue;
            }
            if vma.start() >= start && vma.end() <= end {
                if let Some(entry) = self.vmas.get_mut(&vstart) {
                    entry.set_flags(flags);
                }
                continue;
            }
            self.vmas.remove(&vstart);
            if vma.start() < start {
                let mut left = vma;
                left.set_end(start)?;
                self.vmas.insert(left.start(), left);
            }
            if vma.end() > end {
                let mut right = Vma::new(end, vma.end(), vma.flags())?;
                right.anonymous = true;
                self.vmas.insert(end, right);
            }
            let middle = Vma::new(vma.start().max(start), vma.end().min(end), flags)?;
            // A VMA that straddles a boundary is anonymous by construction:
            // managed stacks were rejected above and image VMAs never split.
            let mut middle = middle;
            middle.anonymous = true;
            self.vmas.insert(middle.start(), middle);
        }
        Ok(())
    }

    fn resolve_page_fault(&mut self, fault: &PageFaultInfo) -> Result<(), UserFaultError> {
        let addr = fault
            .fault_address
            .ok_or(UserFaultError::Unsupported)?
            .into_raw();
        if addr > MAX_USERSPACE_VADDR || fault.kind == Some(PageFaultKind::AddressSize) {
            return Err(UserFaultError::Unmapped);
        }
        let vma = self
            .vmas
            .range(..=addr)
            .next_back()
            .map(|(_, vma)| *vma)
            .filter(|vma| vma.contains(addr))
            .ok_or(UserFaultError::Unmapped)?;
        let access = match fault.access {
            FaultAccess::Read => MemFlags::READ,
            FaultAccess::Write => MemFlags::WRITE,
            FaultAccess::Execute => MemFlags::EXECUTE,
            FaultAccess::CacheMaintenanceOrAddressTranslation => {
                return Err(UserFaultError::Unsupported)
            }
        };
        if fault.kind == Some(PageFaultKind::Permission) {
            let base = addr & !(PageEntry::PAGE_SIZE - 1);
            // Only a page the VMA still lets us write may be detached: after
            // `mprotect` narrows a fork-shared VMA to read-only the retired
            // COW ledger entry outlives the permission, and detaching here
            // would publish a writable leaf the fault would hit again.
            if fault.access == FaultAccess::Write
                && vma.flags().contains(MemFlags::WRITE)
                && self
                    .make_page_private(base, vma.flags())
                    .map_err(|_| UserFaultError::OutOfMemory)?
            {
                return Ok(());
            }
            return Err(UserFaultError::AccessDenied);
        }
        if !vma.flags().contains(MemFlags::USER | access) {
            return Err(UserFaultError::AccessDenied);
        }
        if fault.kind != Some(PageFaultKind::Translation) {
            return Err(UserFaultError::Unsupported);
        }
        let page = PageEntry::PAGE_SIZE;
        let base = addr & !(page - 1);
        let is_stack = self
            .user_stack
            .is_some_and(|layout| layout.bottom() <= addr && addr < layout.top());
        if is_stack {
            if self.mapper.translate(base).is_some() {
                return Ok(());
            }
            self.stack_pages
                .try_reserve(1)
                .map_err(|_| UserFaultError::OutOfMemory)?;
            unsafe {
                self.mapper.map_owned_range(
                    VirtualAddress::new(base),
                    page,
                    attributes(vma.flags()),
                    FrameInit::Zeroed,
                    flush_tlb_all_inner_shareable,
                )
            }
            .map_err(|_| UserFaultError::OutOfMemory)?;
            self.stack_pages.push(base);
            return Ok(());
        }
        if !vma.anonymous {
            return Err(UserFaultError::Unsupported);
        }
        // Another CPU may have published this page while we waited for the lock.
        // Anonymous data pages retain the VMA's permissions for their lifetime.
        if self.mapper.translate(base).is_some() {
            return Ok(());
        }
        self.anonymous_pages
            .try_reserve(1)
            .map_err(|_| UserFaultError::OutOfMemory)?;
        // The VMA owns the whole page. Initialization precedes publication of
        // the leaf, and synchronization covers walkers on every active CPU.
        unsafe {
            self.mapper.map_owned_range(
                VirtualAddress::new(base),
                page,
                attributes(vma.flags()),
                FrameInit::Zeroed,
                flush_tlb_all_inner_shareable,
            )
        }
        .map_err(|_| UserFaultError::OutOfMemory)?;
        self.anonymous_pages.push(base);
        Ok(())
    }

    pub(super) fn copy_anonymous_pages(
        &mut self,
        parent: &mut Self,
        vma: Vma,
    ) -> Result<(), error::Error> {
        for &addr in parent
            .anonymous_pages
            .iter()
            .filter(|&&addr| vma.contains(addr))
        {
            self.anonymous_pages
                .try_reserve(1)
                .map_err(|_| error::code::ENOMEM)?;
            let writable = vma.flags().contains(MemFlags::WRITE);
            if writable {
                self.cow_pages
                    .try_reserve(1)
                    .map_err(|_| error::code::ENOMEM)?;
                parent
                    .cow_pages
                    .try_reserve(1)
                    .map_err(|_| error::code::ENOMEM)?;
                self.cow_pages.push(addr);
                parent.cow_pages.push(addr);
            }
            let flags = if writable {
                vma.flags() & !MemFlags::WRITE
            } else {
                vma.flags()
            };
            unsafe {
                parent.mapper.reprotect_range(
                    VirtualAddress::new(addr),
                    PageEntry::PAGE_SIZE,
                    attributes(flags),
                    flush_tlb_all_inner_shareable,
                )
            }
            .map_err(|_| error::code::ENOMEM)?;
            // The parent is locked and the child's table is still inactive.
            unsafe {
                self.mapper.duplicate_shared_range(
                    &parent.mapper,
                    VirtualAddress::new(addr),
                    PageEntry::PAGE_SIZE,
                    attributes(flags),
                    || {},
                )
            }
            .map_err(|_| error::code::ENOMEM)?;
            self.anonymous_pages.push(addr);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use blueos_test_macro::test;

    fn translation(addr: usize, access: FaultAccess) -> PageFaultInfo {
        PageFaultInfo {
            fault_address: Some(VirtualAddress::new(addr)),
            kind: Some(PageFaultKind::Translation),
            access,
            level: None,
        }
    }

    fn permission(addr: usize, access: FaultAccess) -> PageFaultInfo {
        PageFaultInfo {
            fault_address: Some(VirtualAddress::new(addr)),
            kind: Some(PageFaultKind::Permission),
            access,
            level: None,
        }
    }

    #[test]
    fn anonymous_faults_respect_reservations_and_fork_sparse_pages() {
        let p = PageEntry::PAGE_SIZE;
        let parent = AddressSpace::new().unwrap();
        let read = MemFlags::READ | MemFlags::USER;
        let rw = read | MemFlags::WRITE;
        let end = parent.user_end();
        let start = end - 2 * p;
        assert!(parent.reserve_anonymous(start + 1, end, rw).is_err());
        assert!(parent
            .reserve_anonymous(start, end, rw | MemFlags::GLOBAL)
            .is_err());
        parent.reserve_anonymous(start, end, rw).unwrap();
        parent.reserve_anonymous(p, 2 * p, read).unwrap();
        parent.reserve(2 * p, 3 * p, rw).unwrap();
        for (addr, access, reason) in [
            (end, FaultAccess::Read, UserFaultError::Unmapped),
            (p, FaultAccess::Write, UserFaultError::AccessDenied),
            (start, FaultAccess::Execute, UserFaultError::AccessDenied),
            (2 * p, FaultAccess::Read, UserFaultError::Unsupported),
        ] {
            assert_eq!(
                parent.resolve_page_fault(&translation(addr, access)),
                Err(reason)
            );
        }

        let last = translation(end - 1, FaultAccess::Write);
        parent.resolve_page_fault(&last).unwrap();
        assert!(parent
            .protect_image(start, 2 * p, MemFlags::empty())
            .is_err());
        parent.release_image(start, 2 * p);
        parent.write_image(end - 1, &[0xa5]).unwrap();
        parent.resolve_page_fault(&last).unwrap();
        assert_eq!(parent.state.irqsave_lock().anonymous_pages.len(), 1);

        // The ordinary reservation carries no backing and is not part of this fork.
        parent.remove(2 * p).unwrap();
        let child = AddressSpace::new().unwrap();
        child.duplicate_from(&parent).unwrap();
        let mut byte = [0];
        child.read_image(end - 1, &mut byte).unwrap();
        assert_eq!(byte, [0xa5]);
        child.write_image(end - 1, &[1]).unwrap();
        parent.read_image(end - 1, &mut byte).unwrap();
        assert_eq!(byte, [0xa5]);
        assert_eq!(child.state.irqsave_lock().anonymous_pages.len(), 1);
        child
            .resolve_page_fault(&translation(start, FaultAccess::Read))
            .unwrap();
        child.read_image(start, &mut byte).unwrap();
        assert_eq!(byte, [0]);
    }

    #[test]
    fn concurrent_anonymous_faults_share_one_frame() {
        use crate::sync::ConstBarrier;
        use alloc::sync::Arc;
        let space = Arc::new(AddressSpace::new().unwrap());
        let base = PageEntry::PAGE_SIZE;
        space
            .reserve_anonymous(base, 2 * base, MemFlags::USER | MemFlags::READ)
            .unwrap();
        let start = Arc::new(ConstBarrier::<3>::new());
        let done = Arc::new(ConstBarrier::<3>::new());
        for _ in 0..2 {
            let (space, start, done) = (space.clone(), start.clone(), done.clone());
            crate::thread::spawn(move || {
                start.wait();
                space
                    .resolve_page_fault(&translation(base, FaultAccess::Read))
                    .unwrap();
                done.wait();
            })
            .unwrap();
        }
        start.wait();
        done.wait();
        let state = space.state.irqsave_lock();
        assert_eq!(state.anonymous_pages.as_slice(), &[base]);
        assert!(state.mapper.translate(base).is_some());
    }

    #[test]
    fn anonymous_fault_oom_returns_allocated_tables() {
        use crate::mm::paging::first_fit::{tests::Fixture, FrameState};
        let fixture = Fixture::new([FrameState::Free; 2]);
        let allocator = fixture.frame_allocator();
        let mut state = AddressSpaceState::new(allocator).unwrap();
        let p = PageEntry::PAGE_SIZE;
        let mut vma = Vma::new(p, 2 * p, MemFlags::USER | MemFlags::READ).unwrap();
        vma.anonymous = true;
        state.vmas.insert(p, vma);
        let free = allocator.frame_stats().unwrap().free;
        assert_eq!(
            state.resolve_page_fault(&translation(p, FaultAccess::Read)),
            Err(UserFaultError::OutOfMemory)
        );
        assert!(state.anonymous_pages.is_empty());
        assert!(state.mapper.translate(p).is_none());
        assert_eq!(allocator.frame_stats().unwrap().free, free);
    }

    #[test]
    fn copy_to_user_backs_unmapped_anonymous_pages() {
        const PAGE: usize = PageEntry::PAGE_SIZE;
        const LEN: usize = 3 * PAGE / 2;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let end = space.user_end();
        let start = end - 2 * PAGE;
        space.reserve_anonymous(start, end, rw).unwrap();
        let bytes = alloc::vec![0x5a; LEN];
        assert_eq!(space.copy_to_user(start, &bytes), Ok(LEN));
        let mut read_back = alloc::vec![0; LEN];
        space.read_image(start, &mut read_back).unwrap();
        assert_eq!(read_back, bytes);
        assert_eq!(space.state.irqsave_lock().anonymous_pages.len(), 2);
        // An empty transfer touches no page table at all.
        let before = space.state.irqsave_lock().anonymous_pages.len();
        assert_eq!(space.copy_to_user(end - PAGE, &[]), Ok(0));
        assert_eq!(space.state.irqsave_lock().anonymous_pages.len(), before);
    }

    #[test]
    fn copy_to_user_rejects_unwritable_and_unmapped_ranges() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let read = MemFlags::USER | MemFlags::READ;
        let rw = read | MemFlags::WRITE;
        let end = space.user_end();
        space.reserve_anonymous(p, 2 * p, read).unwrap();
        space.reserve_anonymous(2 * p, 3 * p, rw).unwrap();
        // Read-only reservation, address outside every VMA, NULL and a kernel
        // address all fail without faulting the kernel.
        assert_eq!(
            space.copy_to_user(p, &[1]),
            Err(UserFaultError::AccessDenied)
        );
        assert_eq!(
            space.copy_to_user(3 * p, &[1]),
            Err(UserFaultError::Unmapped)
        );
        assert_eq!(space.copy_to_user(0, &[1]), Err(UserFaultError::Unmapped));
        assert_eq!(
            space.copy_to_user(usize::MAX - 3, &[1, 2, 3, 4, 5]),
            Err(UserFaultError::Unmapped)
        );
        // The writable page is still backed on demand when it is the target.
        assert_eq!(space.copy_to_user(2 * p, &[0x11]), Ok(1));
    }

    #[test]
    fn copy_to_user_delivers_the_valid_prefix() {
        const PAGE: usize = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        space.reserve_anonymous(PAGE, 2 * PAGE, rw).unwrap();
        let bytes = alloc::vec![0x77; 2 * PAGE];
        assert_eq!(space.copy_to_user(PAGE, &bytes), Ok(PAGE));
        let mut read_back = alloc::vec![0; PAGE];
        space.read_image(PAGE, &mut read_back).unwrap();
        assert_eq!(read_back, bytes[..PAGE]);
    }

    #[test]
    fn copy_to_user_detaches_forked_pages() {
        let p = PageEntry::PAGE_SIZE;
        let parent = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let end = parent.user_end();
        let start = end - p;
        parent.reserve_anonymous(start, end, rw).unwrap();
        parent
            .resolve_page_fault(&translation(start, FaultAccess::Write))
            .unwrap();
        parent.write_image(start, &[0xa5]).unwrap();
        let child = AddressSpace::new().unwrap();
        child.duplicate_from(&parent).unwrap();
        assert_eq!(child.copy_to_user(start, &[0x3c]), Ok(1));
        let mut byte = [0];
        child.read_image(start, &mut byte).unwrap();
        assert_eq!(byte, [0x3c]);
        parent.read_image(start, &mut byte).unwrap();
        assert_eq!(byte, [0xa5]);
        assert!(child.state.irqsave_lock().cow_pages.is_empty());
        // The parent still shares its own page and must detach it on its own write.
        assert!(parent.state.irqsave_lock().cow_pages.contains(&start));
        assert_eq!(parent.copy_to_user(start, &[0x66]), Ok(1));
        parent.read_image(start, &mut byte).unwrap();
        assert_eq!(byte, [0x66]);
    }

    #[test]
    fn copy_to_user_oom_leaves_no_leak() {
        use crate::mm::paging::first_fit::{tests::Fixture, FrameState};
        let fixture = Fixture::new([FrameState::Free; 2]);
        let allocator = fixture.frame_allocator();
        let mut state = AddressSpaceState::new(allocator).unwrap();
        let p = PageEntry::PAGE_SIZE;
        let mut vma =
            Vma::new(p, 2 * p, MemFlags::USER | MemFlags::READ | MemFlags::WRITE).unwrap();
        vma.anonymous = true;
        state.vmas.insert(p, vma);
        let free = allocator.frame_stats().unwrap().free;
        assert_eq!(
            state.copy_to_user(p, &[1]),
            Err(UserFaultError::OutOfMemory)
        );
        assert!(state.anonymous_pages.is_empty());
        assert!(state.mapper.translate(p).is_none());
        assert_eq!(allocator.frame_stats().unwrap().free, free);
    }

    #[test]
    fn copy_from_user_reads_anonymous_pages_on_demand() {
        const PAGE: usize = PageEntry::PAGE_SIZE;
        const LEN: usize = 3 * PAGE / 2;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let end = space.user_end();
        let start = end - 2 * PAGE;
        space.reserve_anonymous(start, end, rw).unwrap();
        let bytes = alloc::vec![0x5a; LEN];
        space.populate_anonymous(start, 2 * PAGE, &bytes).unwrap();
        let mut copied = alloc::vec![0; LEN];
        assert_eq!(space.copy_from_user(start, &mut copied), Ok(LEN));
        assert_eq!(copied, bytes);
        // An empty transfer touches no page table at all.
        let before = space.state.irqsave_lock().anonymous_pages.len();
        assert_eq!(space.copy_from_user(end - PAGE, &mut []), Ok(0));
        assert_eq!(space.state.irqsave_lock().anonymous_pages.len(), before);
    }

    #[test]
    fn copy_from_user_rejects_unreadable_and_unmapped_ranges() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let read = MemFlags::USER | MemFlags::READ;
        space.reserve_anonymous(p, 2 * p, read).unwrap();
        space.reserve(2 * p, 3 * p, MemFlags::USER).unwrap();
        let mut byte = [0];
        assert_eq!(
            space.copy_from_user(2 * p, &mut byte),
            Err(UserFaultError::AccessDenied)
        );
        assert_eq!(
            space.copy_from_user(3 * p, &mut byte),
            Err(UserFaultError::Unmapped)
        );
        assert_eq!(
            space.copy_from_user(0, &mut byte),
            Err(UserFaultError::Unmapped)
        );
        let mut bytes = [0; 5];
        assert_eq!(
            space.copy_from_user(usize::MAX - 3, &mut bytes),
            Err(UserFaultError::Unmapped)
        );
        // A readable reservation is backed by a zero page on demand.
        assert_eq!(space.copy_from_user(p, &mut byte), Ok(1));
        assert_eq!(byte, [0]);
    }

    #[test]
    fn copy_from_user_returns_the_valid_prefix() {
        const PAGE: usize = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        space.reserve_anonymous(PAGE, 2 * PAGE, rw).unwrap();
        let bytes = alloc::vec![0x77; PAGE];
        space.populate_anonymous(PAGE, PAGE, &bytes).unwrap();
        let mut copied = alloc::vec![0; 2 * PAGE];
        assert_eq!(space.copy_from_user(PAGE, &mut copied), Ok(PAGE));
        assert_eq!(copied[..PAGE], bytes);
    }

    #[test]
    fn copy_from_user_preserves_fork_shared_pages() {
        let p = PageEntry::PAGE_SIZE;
        let parent = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let end = parent.user_end();
        let start = end - p;
        parent.reserve_anonymous(start, end, rw).unwrap();
        parent
            .resolve_page_fault(&translation(start, FaultAccess::Write))
            .unwrap();
        parent.write_image(start, &[0xa5]).unwrap();
        let child = AddressSpace::new().unwrap();
        child.duplicate_from(&parent).unwrap();
        let mut byte = [0];
        assert_eq!(child.copy_from_user(start, &mut byte), Ok(1));
        assert_eq!(byte, [0xa5]);
        assert!(child.state.irqsave_lock().cow_pages.contains(&start));
        assert!(parent.state.irqsave_lock().cow_pages.contains(&start));
    }

    #[test]
    fn copy_from_user_oom_leaves_no_leak() {
        use crate::mm::paging::first_fit::{tests::Fixture, FrameState};
        let fixture = Fixture::new([FrameState::Free; 2]);
        let allocator = fixture.frame_allocator();
        let mut state = AddressSpaceState::new(allocator).unwrap();
        let p = PageEntry::PAGE_SIZE;
        let mut vma = Vma::new(p, 2 * p, MemFlags::USER | MemFlags::READ).unwrap();
        vma.anonymous = true;
        state.vmas.insert(p, vma);
        let free = allocator.frame_stats().unwrap().free;
        assert_eq!(
            state.copy_from_user(p, &mut [1]),
            Err(UserFaultError::OutOfMemory)
        );
        assert!(state.anonymous_pages.is_empty());
        assert!(state.mapper.translate(p).is_none());
        assert_eq!(allocator.frame_stats().unwrap().free, free);
    }

    #[test]
    fn mprotect_retires_and_restores_anonymous_backing() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let ro = MemFlags::USER | MemFlags::READ;
        let none = MemFlags::USER;
        let start = p;
        space.reserve_anonymous(start, 2 * p, rw).unwrap();
        space.populate_anonymous(start, p, &[0xa5]).unwrap();
        let physical = space.state.irqsave_lock().mapper.translate(start).unwrap();
        // NONE retires the leaf but retains the frame for a later regrant.
        space.mprotect(start, p, none).unwrap();
        {
            let state = space.state.irqsave_lock();
            assert!(state.mapper.translate(start).is_none());
            assert!(state.mapper.has_backing(start));
            assert!(state.mapper.leaf_descriptor(start).is_none());
        }
        assert_eq!(space.state.irqsave_lock().vmas[&start].flags(), none);
        assert_eq!(
            space.resolve_page_fault(&translation(start, FaultAccess::Read)),
            Err(UserFaultError::AccessDenied)
        );
        // Restoring access reuses the same frame and keeps the data.
        space.mprotect(start, p, ro).unwrap();
        {
            let state = space.state.irqsave_lock();
            assert_eq!(state.mapper.translate(start).unwrap(), physical);
            assert_eq!(state.vmas[&start].flags(), ro);
        }
        let mut byte = [0];
        space.read_image(start, &mut byte).unwrap();
        assert_eq!(byte, [0xa5]);
    }

    #[test]
    fn fork_preserves_per_segment_image_permissions() {
        let p = PageEntry::PAGE_SIZE;
        let parent = AddressSpace::new().unwrap();
        let image = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let text = MemFlags::USER | MemFlags::READ | MemFlags::EXECUTE;
        let data = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let end = parent.user_end();
        let start = end - 2 * p;
        // One whole-allocation image VMA keeps the loader's initial flags; the
        // per-segment permissions only exist in the page table.
        parent.load_image_range(start, 2 * p, image).unwrap();
        parent.write_image(start, &[0xa5]).unwrap();
        parent.protect_image(start, p, text).unwrap();
        parent.protect_image(start + p, p, data).unwrap();
        let child = AddressSpace::new().unwrap();
        child.duplicate_from(&parent).unwrap();

        let state = child.state.irqsave_lock();
        let entry = state.mapper.leaf_descriptor(start).unwrap();
        assert_eq!((entry >> 6) & 0b11, 0b11, "child text stays EL0 read-only");
        assert_eq!(entry & (1usize << 54), 0, "child text stays executable");
        assert!(state.mapper.translate(start).is_some());
        // Image pages are never pages the address space owns through
        // `anonymous_pages`, so the fork must ledger them for teardown.
        assert!(state.fork_shared_pages.contains(&start));
        assert!(!state.cow_pages.contains(&start));
        drop(state);

        let state = child.state.irqsave_lock();
        let entry = state.mapper.leaf_descriptor(start + p).unwrap();
        assert_eq!((entry >> 6) & 0b11, 0b11, "child data is EL0 read-only");
        assert_ne!(entry & (1usize << 54), 0, "child data is not executable");
        drop(state);
        let state = child.state.irqsave_lock();
        assert!(state.fork_shared_pages.contains(&(start + p)));
        assert!(state.cow_pages.contains(&(start + p)));
        drop(state);
        let state = parent.state.irqsave_lock();
        assert!(state.cow_pages.contains(&(start + p)));
        assert!(!state.cow_pages.contains(&start));
        // The parent's text leaf is untouched.
        let entry = state.mapper.leaf_descriptor(start).unwrap();
        assert_eq!((entry >> 6) & 0b11, 0b11);
        assert_eq!(entry & (1usize << 54), 0);
        drop(state);

        // Writing the child's data page must detach it; the text page must
        // still execute when the child runs.
        child.write_image(start + p, &[0x3c]).unwrap();
        let mut byte = [0];
        child.read_image(start + p, &mut byte).unwrap();
        assert_eq!(byte, [0x3c]);
        parent.read_image(start + p, &mut byte).unwrap();
        assert_eq!(byte, [0]);
    }

    #[test]
    fn fork_does_not_resurrect_revoked_image_pages() {
        let p = PageEntry::PAGE_SIZE;
        let parent = AddressSpace::new().unwrap();
        let image = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let end = parent.user_end();
        let start = end - 2 * p;
        parent.load_image_range(start, 2 * p, image).unwrap();
        parent.write_image(start, &[0xa5]).unwrap();
        // Revoke the first page only; its frame stays as a retired ledger entry.
        parent.protect_image(start, p, MemFlags::empty()).unwrap();
        let child = AddressSpace::new().unwrap();
        child.duplicate_from(&parent).unwrap();
        {
            let state = child.state.irqsave_lock();
            assert!(state.mapper.translate(start).is_none());
            assert!(!state.fork_shared_pages.contains(&start));
            assert!(state.mapper.translate(start + p).is_some());
            assert!(state.fork_shared_pages.contains(&(start + p)));
        }
        assert!(child.read_image(start, &mut [0]).is_err());
    }

    #[test]
    fn mprotect_write_detaches_a_retired_shared_page() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        // USER-only ({}) flags on a retired page leave the VMA without WRITE, so
        // regranting WRITE has to detach through the restore-then-COW path.
        let start = p;
        space.reserve_anonymous(start, 2 * p, rw).unwrap();
        space.populate_anonymous(start, p, &[0xa5]).unwrap();
        let shared = space.state.irqsave_lock().mapper.translate(start).unwrap();
        space.mprotect(start, p, MemFlags::USER).unwrap();
        space.state.irqsave_lock().cow_pages.push(start);
        space.mprotect(start, p, rw).unwrap();
        let state = space.state.irqsave_lock();
        let private = state.mapper.translate(start).unwrap();
        assert_ne!(private, shared);
        assert_eq!(state.vmas[&start].flags(), rw);
        assert!(!state.cow_pages.contains(&start));
        drop(state);
        let mut byte = [0];
        space.read_image(start, &mut byte).unwrap();
        assert_eq!(byte, [0xa5]);
    }

    #[test]
    fn mprotect_fork_shared_write_grants_one_copy() {
        let p = PageEntry::PAGE_SIZE;
        let parent = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let ro = MemFlags::USER | MemFlags::READ;
        let end = parent.user_end();
        let start = end - p;
        parent.reserve_anonymous(start, end, rw).unwrap();
        parent
            .resolve_page_fault(&translation(start, FaultAccess::Write))
            .unwrap();
        parent.write_image(start, &[0xa5]).unwrap();
        let child = AddressSpace::new().unwrap();
        child.duplicate_from(&parent).unwrap();
        let shared = parent.state.irqsave_lock().mapper.translate(start).unwrap();
        // Revoking write on the child keeps the shared mapping.
        child.mprotect(start, p, ro).unwrap();
        assert!(child.state.irqsave_lock().cow_pages.contains(&start));
        assert_eq!(child.state.irqsave_lock().vmas[&start].flags(), ro);
        assert_eq!(
            child.resolve_page_fault(&permission(start, FaultAccess::Write)),
            Err(UserFaultError::AccessDenied)
        );
        // Granting write again detaches once, without a second COW on the
        // following permission fault.
        child.mprotect(start, p, rw).unwrap();
        {
            let state = child.state.irqsave_lock();
            assert!(!state.cow_pages.contains(&start));
            assert_ne!(state.mapper.translate(start).unwrap(), shared);
            // The detached leaf is writable, so no permission fault can repeat.
            let entry = state.mapper.leaf_descriptor(start).unwrap();
            assert_eq!((entry >> 6) & 3, 1, "EL0 read-write descriptor");
        }
        child.write_image(start, &[0x3c]).unwrap();
        let mut byte = [0];
        child.read_image(start, &mut byte).unwrap();
        assert_eq!(byte, [0x3c]);
        parent.read_image(start, &mut byte).unwrap();
        assert_eq!(byte, [0xa5]);
        let state = parent.state.irqsave_lock();
        assert!(state.cow_pages.contains(&start));
        assert_eq!(state.vmas[&start].flags(), rw);
    }

    #[test]
    fn mprotect_records_flags_for_unbacked_pages() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let ro = MemFlags::USER | MemFlags::READ;
        space.reserve_anonymous(p, 2 * p, rw).unwrap();
        space.mprotect(p, p, ro).unwrap();
        assert_eq!(space.state.irqsave_lock().vmas[&p].flags(), ro);
        assert_eq!(
            space.resolve_page_fault(&translation(p, FaultAccess::Write)),
            Err(UserFaultError::AccessDenied)
        );
        space
            .resolve_page_fault(&translation(p, FaultAccess::Read))
            .unwrap();
        let state = space.state.irqsave_lock();
        assert_eq!(state.anonymous_pages.as_slice(), &[p]);
        let entry = state.mapper.leaf_descriptor(p).unwrap();
        assert_eq!((entry >> 6) & 3, 3, "EL0 read-only descriptor");
    }

    #[test]
    fn mprotect_rejects_invalid_flags_and_unmapped_ranges() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let ro = MemFlags::USER | MemFlags::READ;
        space.reserve_anonymous(p, 2 * p, rw).unwrap();
        space.reserve_anonymous(3 * p, 4 * p, rw).unwrap();
        let end = space.user_end();
        assert_eq!(space.mprotect(p + 1, p, ro), Err(error::code::EINVAL));
        // The zero-length no-op is decided before the flags are validated.
        assert_eq!(space.mprotect(p, 0, MemFlags::empty()), Ok(()));
        assert_eq!(space.mprotect(p, 0, MemFlags::USER), Ok(()));
        assert_eq!(
            space.mprotect(p, p, MemFlags::empty()),
            Err(error::code::EINVAL)
        );
        assert_eq!(
            space.mprotect(p, p, MemFlags::READ),
            Err(error::code::EINVAL)
        );
        assert_eq!(
            space.mprotect(p, p, MemFlags::USER | MemFlags::GLOBAL),
            Err(error::code::EINVAL)
        );
        assert_eq!(
            space.mprotect(p, p, MemFlags::USER | MemFlags::WRITE | MemFlags::EXECUTE),
            Err(error::code::EINVAL)
        );
        // Holes, unmapped ranges and overflowing ranges are ENOMEM.
        assert_eq!(space.mprotect(2 * p, p, ro), Err(error::code::ENOMEM));
        assert_eq!(space.mprotect(p, 3 * p, ro), Err(error::code::ENOMEM));
        assert_eq!(space.mprotect(4 * p, p, ro), Err(error::code::ENOMEM));
        assert_eq!(space.mprotect(end, p, ro), Err(error::code::ENOMEM));
        assert_eq!(space.mprotect(end - p, 2 * p, ro), Err(error::code::ENOMEM));
        assert_eq!(space.mprotect(p, usize::MAX, ro), Err(error::code::ENOMEM));
    }

    #[test]
    fn mprotect_protects_the_managed_stack() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let ro = MemFlags::USER | MemFlags::READ;
        let layout = space.init_user_stack(2 * p).unwrap();
        assert_eq!(
            space.mprotect(layout.guard_start(), p, ro),
            Err(error::code::EINVAL)
        );
        assert_eq!(
            space.mprotect(layout.bottom(), p, ro),
            Err(error::code::EINVAL)
        );
        // The stack VMA must keep its exact [bottom, top) span for fork, so it
        // is not reprotectable either.
        assert_eq!(
            space.mprotect(layout.bottom(), 2 * p, ro),
            Err(error::code::EINVAL)
        );
        assert_eq!(
            space.state.irqsave_lock().vmas[&layout.bottom()].flags(),
            MemFlags::USER | MemFlags::READ | MemFlags::WRITE
        );
    }

    #[test]
    fn mprotect_keeps_the_heap_metadata_consistent() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let ro = MemFlags::USER | MemFlags::READ;
        space.initialize_brk(p).unwrap();
        assert_eq!(space.set_brk(3 * p), 3 * p);
        assert_eq!(
            space.state.irqsave_lock().vmas[&p].flags(),
            MemFlags::USER | MemFlags::READ | MemFlags::WRITE
        );
        // A partial overlap would detach the heap VMA from the break.
        assert_eq!(space.mprotect(p, p, ro), Err(error::code::EINVAL));
        // Covering the heap whole is allowed and keeps `set_brk` working.
        space.mprotect(p, 2 * p, ro).unwrap();
        assert_eq!(space.state.irqsave_lock().vmas[&p].flags(), ro);
        assert_eq!(space.set_brk(2 * p), 2 * p);
        assert_eq!(space.state.irqsave_lock().vmas[&p].flags(), ro);
        assert_eq!(space.state.irqsave_lock().heap_break, 2 * p);
        // A regranted break can grow back: the VMA still ends at the break.
        assert_eq!(space.set_brk(3 * p), 3 * p);
        assert_eq!(space.state.irqsave_lock().vmas[&p].end(), 3 * p);
    }

    #[test]
    fn mprotect_splits_anonymous_vmas_and_spares_images() {
        let p = PageEntry::PAGE_SIZE;
        let space = AddressSpace::new().unwrap();
        let rw = MemFlags::USER | MemFlags::READ | MemFlags::WRITE;
        let ro = MemFlags::USER | MemFlags::READ;
        space.reserve_anonymous(p, 5 * p, rw).unwrap();
        space.mprotect(2 * p, p, ro).unwrap();
        {
            let state = space.state.irqsave_lock();
            let flags: Vec<_> = state.vmas.values().map(|vma| vma.flags()).collect();
            assert_eq!(flags, [rw, ro, rw]);
            assert!(state.vmas.values().all(|vma| vma.anonymous));
        }
        // Image VMAs keep their metadata; only the leaves are rewritten.
        let space = AddressSpace::new().unwrap();
        space.load_image_range(p, 2 * p, rw).unwrap();
        space.write_image(p, &[0xa5]).unwrap();
        space.protect_image(p, 2 * p, MemFlags::empty()).unwrap();
        space.mprotect(p, 2 * p, ro).unwrap();
        let mut byte = [0];
        space.read_image(p, &mut byte).unwrap();
        assert_eq!(byte, [0xa5]);
        assert_eq!(space.state.irqsave_lock().vmas[&p].flags(), rw);
    }

    #[test]
    fn mprotect_failure_leaves_metadata_and_ledgers_untouched() {
        use crate::mm::paging::first_fit::{tests::Fixture, FrameState};
        let fixture = Fixture::new([FrameState::Free; 8]);
        let allocator = fixture.frame_allocator();
        let mut state = AddressSpaceState::new(allocator).unwrap();
        let p = PageEntry::PAGE_SIZE;
        let ro = MemFlags::USER | MemFlags::READ;
        let mut vma = Vma::new(p, 2 * p, ro).unwrap();
        vma.anonymous = true;
        state.vmas.insert(p, vma);
        state
            .resolve_page_fault(&translation(p, FaultAccess::Read))
            .unwrap();
        state.cow_pages.push(p);
        // Exhaust every frame so the write-grant cannot allocate a copy.
        while allocator.alloc_frame().is_some() {}
        assert_eq!(
            state.mprotect(p, p, ro | MemFlags::WRITE),
            Err(error::code::ENOMEM)
        );
        assert_eq!(state.vmas[&p].flags(), ro);
        assert!(state.cow_pages.contains(&p));
        assert_eq!(state.anonymous_pages.as_slice(), &[p]);
    }
}
