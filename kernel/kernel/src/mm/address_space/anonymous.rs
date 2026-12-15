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
            if fault.access == FaultAccess::Write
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
}
