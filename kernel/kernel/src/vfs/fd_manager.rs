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

//! vfs_fd.rs

use crate::{
    error::{code, Error},
    vfs::{
        dcache::Dcache,
        file::{FileOps, OpenFlags},
        path,
    },
};
use alloc::{sync::Arc, vec, vec::Vec};
use core::ffi::c_int;
use log::warn;

#[cfg(not(enable_process))]
pub(super) static SHARED_FDS: spin::Once<crate::sync::SpinLock<FdManager>> = spin::Once::new();

/// Standard file descriptors
pub const STDIN_FILENO: c_int = 0;
pub const STDOUT_FILENO: c_int = 1;
pub const STDERR_FILENO: c_int = 2;
/// First available file descriptor
pub const FIRST_FD: usize = 3;

/// File descriptor manager
#[derive(Clone)]
pub struct FdManager {
    /// File descriptor table
    fds: Vec<Option<Arc<dyn FileOps>>>,
}

impl FdManager {
    /// Create new file descriptor manager
    pub fn new() -> Self {
        Self {
            fds: vec![None; FIRST_FD],
        }
    }

    pub fn init_stdio(&mut self) -> Result<(), Error> {
        let stdin = path::open_path("/dev/console", libc::O_RDONLY, 0o666)?;
        let stdout = path::open_path("/dev/console", libc::O_WRONLY, 0o666)?;
        let stderr = path::open_path("/dev/console", libc::O_WRONLY, 0o666)?;

        self.fds[STDIN_FILENO as usize] = Some(Arc::new(stdin));
        self.fds[STDOUT_FILENO as usize] = Some(Arc::new(stdout));
        self.fds[STDERR_FILENO as usize] = Some(Arc::new(stderr));

        Ok(())
    }

    /// Allocate the lowest free descriptor.
    ///
    /// Linux guarantees `open()` returns the lowest unused descriptor, and a
    /// program that closed one of 0/1/2 gets *that* number back, not a fresh
    /// arbitrary one. Callers depend on it: busybox's init closes fd 0 and
    /// only treats `open(tty)` as successful when it returns 0 before wiring
    /// 0/1/2 to the new terminal.
    pub fn alloc_fd(&mut self, file: Arc<dyn FileOps>) -> c_int {
        self.alloc_fd_from(0, file)
    }

    /// Allocate the lowest free descriptor >= `minfd`.
    fn alloc_fd_from(&mut self, minfd: usize, file: Arc<dyn FileOps>) -> c_int {
        let mut fd = minfd;
        while fd < self.fds.len() && self.fds[fd].is_some() {
            fd += 1;
        }
        if fd >= self.fds.len() {
            self.fds.resize(fd + 1, None);
        }
        self.fds[fd] = Some(file);
        fd as c_int
    }

    /// Duplicate file descriptor
    pub fn dup_fd(&mut self, fd: c_int, minfd: c_int, close_on_exec: bool) -> Result<c_int, Error> {
        let Some(file) = self.get_file_ops(fd) else {
            return Err(code::EBADF);
        };
        // `F_DUPFD` without an explicit minimum (`dup()`) is "lowest free >= 0"
        // on Linux, but every in-tree caller passes a non-negative `minfd`.
        let minfd = minfd.max(0) as usize;
        // Duplicate before inserting so a failed `dup` leaves the table intact.
        let file2 = file.dup(close_on_exec)?;
        Ok(self.alloc_fd_from(minfd, file2))
    }

    /// Duplicate `oldfd` into exactly `newfd` for `dup3`, replacing an open
    /// target. Returns the old target for closing outside the table lock.
    pub fn dup3_fd(
        &mut self,
        oldfd: c_int,
        newfd: c_int,
        close_on_exec: bool,
    ) -> Result<Option<Arc<dyn FileOps>>, Error> {
        let Some(file) = self.get_file_ops(oldfd) else {
            return Err(code::EBADF);
        };
        // Duplicate first so a failure leaves the original target intact.
        let file2 = file.dup(close_on_exec)?;
        if self.is_valid_fd(newfd) {
            Ok(self.fds[newfd as usize].replace(file2))
        } else {
            let fd = self.alloc_fd_from(newfd as usize, file2);
            debug_assert_eq!(fd, newfd);
            Ok(None)
        }
    }

    /// Free file descriptor
    pub fn free_fd(&mut self, fd: c_int) -> Result<(), Error> {
        // close stdio is allowed
        if fd as usize >= self.fds.len() {
            warn!("[fd] free_fd: Invalid fd: {}", fd);
            return Err(code::EBADF);
        }

        if self.fds[fd as usize].is_none() {
            warn!("[fd] free_fd: Fd {} not in use", fd);
            return Err(code::EBADF);
        }

        // The slot just freed is immediately available again: `alloc_fd`
        // always scans from 0, so no cached "next" index is involved.
        self.fds[fd as usize] = None;
        Ok(())
    }

    /// Get file operation
    pub fn get_file_ops(&self, fd: c_int) -> Option<Arc<dyn FileOps>> {
        if fd < 0 || fd as usize >= self.fds.len() {
            warn!("[fd] get_file_ops: Invalid fd: {}", fd);
            return None;
        }

        match self.fds[fd as usize].as_ref() {
            Some(file) => Some(file.clone()),
            None => {
                warn!("[fd] get_file_ops: Fd {} not found", fd);
                None
            }
        }
    }

    /// Get the dcache entry backing a descriptor, when it has one.
    pub fn get_dcache(&self, fd: c_int) -> Option<Arc<Dcache>> {
        self.get_file_ops(fd)?.dcache()
    }

    /// Check if file descriptor is valid
    pub fn is_valid_fd(&self, fd: c_int) -> bool {
        fd >= 0 && (fd as usize) < self.fds.len() && self.fds[fd as usize].is_some()
    }

    /// Get current number of allocated file descriptors
    pub fn count(&self) -> usize {
        self.fds.iter().filter(|fd| fd.is_some()).count()
    }

    /// Close every file descriptor marked `FD_CLOEXEC` (`O_CLOEXEC`).
    pub fn close_cloexec_fds(&mut self) {
        for slot in self.fds.iter_mut() {
            if let Some(ops) = slot.as_ref()
                && ops
                    .flags()
                    .contains(OpenFlags::O_CLOEXEC)
                    .then(|| ops.close())
                    .is_some()
            {
                *slot = None;
            }
        }
        // Nothing else to do: `alloc_fd` scans the table from 0 on every call,
        // so the freed slots are reused without any cached index to maintain.
    }
}
