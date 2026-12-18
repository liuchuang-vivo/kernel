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

use crate::syscall_handlers::Context;
use core::ffi::c_int;

#[inline]
pub fn do_fcntl(fd: c_int, cmd: c_int, arg: usize) -> c_int {
    super::super::vfs_syscalls::fcntl(fd, cmd, arg)
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, fd, c_int);
    map_args!(ctx.args, 1, cmd, c_int);
    map_args!(ctx.args, 2, arg, usize);
    do_fcntl(fd, cmd, arg) as usize
}
