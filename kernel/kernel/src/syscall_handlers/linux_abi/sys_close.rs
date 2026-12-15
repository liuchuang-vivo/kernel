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

//! Linux `close(2)`.
//!
//! The VFS side already follows the Linux contract: the descriptor is released
//! first and the underlying `FileOps::close` runs outside the fd table lock, so
//! a failing close never leaves the descriptor behind and never has to be
//! retried. This module only unwraps the single argument.
//!
//! FIXME: closing a stdio descriptor can shut down the whole UART. `/dev/console`
//! is opened three times for fd 0/1/2, but `device.open()` runs once, when the
//! devfs node is created, and `TmpInode::close` forwards every `close()` to
//! `device.close()`; `Serial::close` disables the device once its owner count
//! reaches zero and never re-enables it. Until that accounting is paired up, a
//! user program that closes fd 1 or 2 silences all console output.

use crate::syscall_handlers::Context;
use core::ffi::c_int;

#[inline]
pub fn do_close(fd: c_int) -> isize {
    super::super::vfs_syscalls::close(fd) as isize
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, fd, c_int);
    do_close(fd) as usize
}
