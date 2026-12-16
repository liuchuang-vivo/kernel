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
use core::ffi::c_char;

#[inline]
pub fn do_execve(
    path: *const c_char,
    argv: *const *const c_char,
    envp: *const *const c_char,
) -> isize {
    super::super::execve_impl(path, argv, envp) as isize
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, path, *const c_char);
    map_args!(ctx.args, 1, argv, *const *const c_char);
    map_args!(ctx.args, 2, envp, *const *const c_char);
    do_execve(path, argv, envp) as usize
}

#[cfg(all(test, user_mode, enable_vfs))]
mod tests {
    use super::*;
    use blueos_test_macro::test;

    #[test]
    fn do_execve_rejects_a_null_path() {
        assert_eq!(
            do_execve(core::ptr::null(), core::ptr::null(), core::ptr::null()),
            -(libc::EFAULT as isize)
        );
    }

    #[test]
    fn dispatch_routes_execve_to_the_handler() {
        let ctx = Context {
            nr: linux_syscalls::LinuxSysno::Execve as usize,
            args: [0, 0, 0, 0, 0, 0],
        };
        assert_eq!(
            crate::syscall_handlers::dispatch_syscall(&ctx),
            -(libc::EFAULT as isize) as usize
        );
    }
}
