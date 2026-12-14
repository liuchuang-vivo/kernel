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

use crate::syscall_handlers::Context;
use core::ffi::{c_char, c_int};

#[inline]
pub fn do_openat(dirfd: c_int, path: *const c_char, flags: c_int, mode: libc::mode_t) -> isize {
    super::super::vfs_syscalls::openat(dirfd, path, flags, mode) as isize
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, dirfd, c_int);
    map_args!(ctx.args, 1, path, *const c_char);
    map_args!(ctx.args, 2, flags, c_int);
    map_args!(ctx.args, 3, mode, libc::mode_t);
    do_openat(dirfd, path, flags, mode) as usize
}
