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

//! Linux `clone(2)`.
//!
//! BlueKernel has no shared address space, no saved TLS register, no signal
//! delivery, and no exit-time futex wake, so the only clone flavor that can be
//! honored is the fork-like one: a new process with a copy-on-write duplicate
//! of the parent's address space and one new user thread. Explicit requests
//! for the unsupported flavors (`CLONE_VM`, `CLONE_THREAD`, `CLONE_SETTLS`,
//! `CLONE_VFORK`, `CLONE_FILES`, `CLONE_FS`, `CLONE_SIGHAND`, ...) are
//! rejected with `EINVAL` instead of silently degrading to fork semantics,
//! which would break userspace that relies on shared memory, shared file
//! tables, or thread-local storage. `CLONE_CHILD_CLEARTID` is accepted but not
//! acted on: with `CLONE_VM`/`CLONE_THREAD` rejected the child owns a private
//! COW duplicate, so the exit-time tid clear could never be observed by the
//! parent — see the `TODO` in [`do_clone`].
//!
//! The aarch64/riscv64 raw syscall ABI is
//! `clone(flags, stack, parent_tid, tls, child_tid)`; the C `clone()` wrapper
//! takes `(flags, stack, parent_tid, child_tid, tls)` and swaps the last two
//! when it issues the syscall (`__ASSUME_CLONE_BACKWARDS`). A zero `stack`
//! copies the parent's user stack pointer (`fork` through `clone`). The termination
//! signal in the low byte is validated but never delivered: the kernel has no
//! signal machinery. `tls` is ignored unless `CLONE_SETTLS` asks for it, and
//! that request is rejected.
//!
//! The child resumes at the parent's EL0 return PC with `x0 = 0`, like the
//! native `fork` syscall (`fork_impl` in `syscall_handlers/mod.rs`). The
//! parent's live EL0 frame is read from the kernel stack with
//! [`arch::Context::current_el0_svc_frame`]; `saved_sp` is only published on
//! switch-out, so while the syscall runs it is 0 and cannot be used here.

use crate::syscall_handlers::Context;
use core::ffi::{c_int, c_long};

/// Low byte of `flags`: the signal sent to the parent on child termination.
#[cfg(all(user_mode, enable_vfs))]
const CSIGNAL: u64 = 0x0000_00ff;

/// Store the child TID in the parent's memory before the child runs.
#[cfg(all(user_mode, enable_vfs))]
const CLONE_PARENT_SETTID: u64 = 0x0010_0000;

/// Store the child TID in the child's own memory before it starts.
#[cfg(all(user_mode, enable_vfs))]
const CLONE_CHILD_SETTID: u64 = 0x0100_0000;

/// Clear the child TID and futex-wake on thread exit. Accepted but not acted
/// on; see the `TODO` in [`do_clone`].
#[cfg(all(user_mode, enable_vfs))]
const CLONE_CHILD_CLEARTID: u64 = 0x0020_0000;

/// `_NSIG`: the largest acceptable termination signal is `_NSIG - 1`.
#[cfg(all(user_mode, enable_vfs))]
const NSIG: u64 = 64;

/// Bits this implementation can honor: the termination signal (accepted but
/// not delivered), the two TID-store requests, and the TID-clear request
/// (accepted but not acted on; see the `TODO` in [`do_clone`]).
#[cfg(all(user_mode, enable_vfs))]
const SUPPORTED_FLAGS: u64 =
    CSIGNAL | CLONE_PARENT_SETTID | CLONE_CHILD_SETTID | CLONE_CHILD_CLEARTID;

/// Detach a built-but-never-scheduled clone thread and release its process.
///
/// `Builder::build` links every thread into the global queue, and a later
/// `add_thread` may also have linked it into the child process. Both links are
/// dropped here; `destroy_process` then removes the empty child from the
/// process table. Failure paths only run once the child has been forked, so
/// this keeps a failed clone from leaking a ghost process or thread.
#[cfg(all(user_mode, enable_vfs))]
fn abandon_clone(child: &crate::process::Process, node: &crate::thread::ThreadNode) {
    let mut t = node.clone();
    child.remove_thread(&mut t);
    crate::thread::GlobalQueueVisitor::remove(&mut t);
    let _ = crate::process::ProcessManager::get().destroy_process(child.pid());
}

#[cfg(not(all(user_mode, enable_vfs)))]
pub fn do_clone(
    _flags: c_long,
    _stack: usize,
    _parent_tid: *mut c_int,
    _child_tid: *mut c_int,
    _tls: usize,
) -> isize {
    -(libc::ENOSYS as isize)
}

#[cfg(all(user_mode, enable_vfs))]
pub fn do_clone(
    flags: c_long,
    stack: usize,
    parent_tid: *mut c_int,
    child_tid: *mut c_int,
    _tls: usize,
) -> isize {
    use crate::{
        arch::Context as ArchContext,
        process::ProcessManager,
        scheduler,
        thread::{self, Builder, Entry},
    };

    let bits = flags as u64;
    if bits & !SUPPORTED_FLAGS != 0 {
        log::warn!("clone: unsupported flags {:#x}", bits);
        return -(libc::EINVAL as isize);
    }
    // Linux rejects signals that do not fit in `_NSIG - 1`.
    if (bits & CSIGNAL) >= NSIG {
        return -(libc::EINVAL as isize);
    }

    let Some(parent) = crate::process::current_process() else {
        return -(libc::EPERM as isize);
    };
    let current = scheduler::current_thread_ref();
    if current.kind() != thread::ThreadKind::User {
        return -(libc::EPERM as isize);
    }

    // `saved_sp` is 0 while the thread runs, so take the live EL0 syscall
    // return frame from the kernel stack instead.
    let parent_ctx: &ArchContext = unsafe { &*ArchContext::current_el0_svc_frame() };

    let child = match ProcessManager::get().fork_process(&parent) {
        Ok(c) => c,
        Err(_) => return -(libc::ENOMEM as isize),
    };
    let child_pid = child.pid().0 as c_long;

    // Fork semantics: the child resumes at the parent's return PC with the
    // parent's registers and condition flags intact, only `x0` becomes 0. Do
    // not call `init_user` here: it resets `spsr`, discarding the parent's
    // NZCV. `Builder::build` only needs a placeholder entry, since the frame
    // below overwrites the forged one.
    let mut child_ctx: ArchContext = unsafe { core::ptr::read(parent_ctx) };
    child_ctx.x0 = 0;
    // A zero `stack` keeps the parent's user stack pointer (fork-style).
    if stack != 0 {
        child_ctx.sp_el0 = stack;
    }

    let child_thread = Builder::new(Entry::User {
        pc: child_ctx.elr,
        sp: child_ctx.sp_el0,
    })
    .build();
    {
        let mut w = child_thread.lock();
        let dst = w.saved_sp() as *mut ArchContext;
        unsafe { core::ptr::write(dst, child_ctx) };
    }

    // With no `CLONE_THREAD` the child's TID is its PID.
    let tid = child.pid().0 as c_int;
    let tid_bytes = tid.to_ne_bytes();

    // TODO(clone): honor `CLONE_CHILD_CLEARTID`. Linux clears the word at
    // `child_tid` in the child's address space when its last thread exits and
    // then futex-wakes on it (glibc/musl pass this for every `fork`, and the
    // aarch64 ABI has no separate `fork` syscall). The flag is accepted but
    // ignored here: `CLONE_VM`/`CLONE_THREAD` are rejected, so the child owns
    // a private COW copy and the parent can never observe the cleared word,
    // and the linux_abi layer has no futex syscall a wake could pair with.
    // A faithful implementation needs (1) a `clear_child_tid` field on
    // `Thread`, (2) recording the child's `child_tid` here, (3) an exit-time
    // `copy_to_user(addr, &[0u8; 4])` from `scheduler::cleanup_retired_thread`
    // (the cold path), plus (4) a user-VA-addressed futex wake once the
    // linux_abi futex syscalls exist. (1)–(3) are self-contained; (4) only
    // matters if a shared address space is ever supported.

    // `CLONE_PARENT_SETTID` publishes the TID to the still-running parent.
    if (bits & CLONE_PARENT_SETTID) != 0
        && parent
            .address_space()
            .copy_to_user(parent_tid as usize, &tid_bytes)
            .is_err()
    {
        abandon_clone(&child, &child_thread);
        return -(libc::EFAULT as isize);
    }
    // `CLONE_CHILD_SETTID` writes through the child's (inactive) page table;
    // the write detaches any COW page it lands on, so the child cannot see the
    // parent's bytes through the shared frame.
    if (bits & CLONE_CHILD_SETTID) != 0
        && child
            .address_space()
            .copy_to_user(child_tid as usize, &tid_bytes)
            .is_err()
    {
        abandon_clone(&child, &child_thread);
        return -(libc::EFAULT as isize);
    }

    if !child.add_thread(child_thread.clone()) {
        abandon_clone(&child, &child_thread);
        return -(libc::EAGAIN as isize);
    }

    if scheduler::queue_ready_thread(thread::IDLE, child_thread.clone()).is_err() {
        abandon_clone(&child, &child_thread);
        return -(libc::EAGAIN as isize);
    }

    child_pid as isize
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, flags, c_long);
    map_args!(ctx.args, 1, stack, usize);
    map_args!(ctx.args, 2, parent_tid, *mut c_int);
    // aarch64/riscv64 raw syscall order: args 3/4 are (tls, child_tid), the
    // opposite of the C wrapper's (child_tid, tls).
    map_args!(ctx.args, 3, tls, usize);
    map_args!(ctx.args, 4, child_tid, *mut c_int);
    log::info!(
        "clone(0x{:x}, 0x{:x}, {:?}, 0x{:x}, {:?})",
        flags,
        stack,
        parent_tid,
        tls,
        child_tid
    );
    do_clone(flags, stack, parent_tid, child_tid, tls) as usize
}

#[cfg(all(test, user_mode, enable_vfs))]
mod tests {
    use super::*;
    use blueos_test_macro::test;
    use core::ffi::c_long;

    const SIGCHLD: c_long = 17;
    const CLONE_VM: c_long = 0x0000_0100;

    /// A shared address space is not available, so the request must fail
    /// outright instead of running with fork semantics.
    #[test]
    fn do_clone_rejects_unsupported_flags() {
        let null = core::ptr::null_mut();
        assert_eq!(
            do_clone(SIGCHLD | CLONE_VM, 0, null, null, 0),
            -(libc::EINVAL as isize)
        );
    }

    /// The termination signal must fit in `_NSIG - 1`, as on Linux.
    #[test]
    fn do_clone_rejects_an_out_of_range_signal() {
        let null = core::ptr::null_mut();
        assert_eq!(
            do_clone(NSIG as c_long, 0, null, null, 0),
            -(libc::EINVAL as isize)
        );
    }

    /// Unit tests run on kernel threads; a valid fork-style request stops at
    /// the EL0 privilege check before any process is forked.
    #[test]
    fn do_clone_requires_a_user_thread() {
        let null = core::ptr::null_mut();
        assert_eq!(do_clone(SIGCHLD, 0, null, null, 0), -(libc::EPERM as isize));
    }
}
