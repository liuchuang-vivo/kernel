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

//! Linux `dup(2)`, `dup3(2)`, and the `dup2` operation represented by
//! `dup3(oldfd, newfd, 0)` on aarch64/riscv64.

pub mod dup {
    use crate::syscall_handlers::Context;
    use core::ffi::c_int;

    #[inline]
    pub fn handle_context(ctx: &Context) -> usize {
        map_args!(ctx.args, 0, oldfd, c_int);
        crate::syscall_handlers::vfs_syscalls::dup(oldfd) as usize
    }
}

pub mod dup3 {
    use crate::syscall_handlers::Context;
    use core::ffi::c_int;

    #[inline]
    pub fn handle_context(ctx: &Context) -> usize {
        map_args!(ctx.args, 0, oldfd, c_int);
        map_args!(ctx.args, 1, newfd, c_int);
        map_args!(ctx.args, 2, flags, c_int);
        crate::syscall_handlers::vfs_syscalls::dup3(oldfd, newfd, flags) as usize
    }
}
