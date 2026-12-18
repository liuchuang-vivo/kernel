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

#[cfg(all(enable_process, paging))]
pub(super) mod sys_brk;
pub(super) mod sys_chdir;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_clone;
pub(super) mod sys_close;
pub(super) mod sys_dup;
pub(super) use sys_dup::{dup, dup3};
pub(super) mod sys_execve;
pub(super) mod sys_faccessat;
pub(super) mod sys_faccessat2;
pub(super) mod sys_fcntl;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_fstat;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_getpid;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_mmap;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_mprotect;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_munmap;
pub(super) mod sys_openat;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_read;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_write;
#[cfg(all(enable_process, paging))]
pub(super) mod sys_writev;

#[cfg(not(all(enable_process, paging)))]
pub(super) use unsupported::{
    self as sys_brk, self as sys_clone, self as sys_fstat, self as sys_getpid, self as sys_mmap,
    self as sys_mprotect, self as sys_munmap, self as sys_read, self as sys_write,
    self as sys_writev,
};

#[cfg(not(all(enable_process, paging)))]
pub(super) mod unsupported {
    use crate::syscall_handlers::Context;

    pub fn handle_context(_ctx: &Context) -> usize {
        -(libc::ENOSYS as isize) as usize
    }
}
