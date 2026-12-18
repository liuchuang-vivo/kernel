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
        file::{AccessMode, FileOps, OpenFlags},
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
    /// Linux guarantees `open()` returns the lowest unused descriptor.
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

    /// Prepare a duplicate file object without invoking device callbacks while
    /// the descriptor table is locked. The caller commits it with `install_dup`.
    pub fn dup_file(
        &self,
        fd: c_int,
        close_on_exec: bool,
    ) -> Result<(AccessMode, OpenFlags, Arc<Dcache>), Error> {
        let Some(file) = self.get_file_ops(fd) else {
            return Err(code::EBADF);
        };
        let mut flags = file.flags();
        flags.set(OpenFlags::O_CLOEXEC, close_on_exec);
        let dcache = file.dcache().ok_or(code::EBADF)?;
        Ok((file.access_mode(), flags, dcache))
    }

    /// Install a file object opened by `File::new` after `dup_file`.
    pub fn install_dup(
        &mut self,
        minfd: usize,
        file: Arc<dyn FileOps>,
    ) -> (c_int, Option<Arc<dyn FileOps>>) {
        let fd = self.alloc_fd_from(minfd, file);
        (fd, None)
    }

    /// Duplicate `oldfd` into exactly `newfd`, returning the replaced target.
    pub fn install_dup_at(
        &mut self,
        newfd: c_int,
        file: Arc<dyn FileOps>,
    ) -> (c_int, Option<Arc<dyn FileOps>>) {
        if self.is_valid_fd(newfd) {
            let replaced = self.fds[newfd as usize].replace(file);
            (newfd, replaced)
        } else {
            let fd = self.alloc_fd_from(newfd as usize, file);
            debug_assert_eq!(fd, newfd);
            (fd, None)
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

    /// Remove every file descriptor marked `FD_CLOEXEC` (`O_CLOEXEC`).
    /// Callers close the returned files after releasing the descriptor-table lock.
    pub fn take_cloexec_fds(&mut self) -> Vec<Arc<dyn FileOps>> {
        let mut files = Vec::new();
        for slot in self.fds.iter_mut() {
            if let Some(ops) = slot.as_ref()
                && ops.flags().contains(OpenFlags::O_CLOEXEC)
            {
                files.push(slot.take().unwrap());
            }
        }
        files
    }

    /// Detach every descriptor before its files are closed outside the table lock.
    pub fn take_all_fds(&mut self) -> Vec<Arc<dyn FileOps>> {
        self.fds.iter_mut().filter_map(Option::take).collect()
    }
}
