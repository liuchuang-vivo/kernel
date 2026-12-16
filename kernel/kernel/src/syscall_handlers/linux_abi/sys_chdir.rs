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
pub fn do_chdir(path: *const c_char) -> isize {
    super::super::vfs_syscalls::chdir(path) as isize
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, path, *const c_char);
    do_chdir(path) as usize
}

#[cfg(all(test, enable_vfs, enable_process))]
mod tests {
    use super::*;
    use crate::{process::current_process, vfs::path};
    use alloc::sync::Arc;
    use blueos_test_macro::test;

    /// The Linux table entry routes nr 49 to this handler, which moves the
    /// owning process's cwd anchor. The anchor is restored afterwards so the
    /// test leaves no trace on the shared process.
    #[test]
    fn dispatch_routes_chdir_to_the_process_cwd() {
        let owner = current_process().expect("test thread must own a process");
        let saved_cwd = owner.cwd();
        let dev = path::lookup_path(None, "/dev").expect("/dev must be mounted");

        let ctx = Context {
            nr: linux_syscalls::LinuxSysno::Chdir as usize,
            args: [c"/dev".as_ptr() as usize, 0, 0, 0, 0, 0],
        };
        assert_eq!(crate::syscall_handlers::dispatch_syscall(&ctx), 0);
        assert!(Arc::ptr_eq(&owner.cwd(), &dev));

        owner.set_cwd(saved_cwd);
    }

    /// The handler forwards the VFS result untouched: a failed lookup keeps
    /// the error code `vfs_syscalls::chdir` already returns.
    #[test]
    fn do_chdir_preserves_the_vfs_error_code() {
        assert_eq!(
            do_chdir(c"/no-such-linux-chdir".as_ptr()),
            -(libc::EINVAL as isize)
        );
    }
}
