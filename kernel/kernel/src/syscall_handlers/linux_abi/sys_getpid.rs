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

//! Linux `getpid(2)`.
//!
//! The current thread's owning process carries the PID, so the
//! `Weak<Process>` link installed by `Process::add_thread` is all that is
//! needed. Kernel threads have no process and never reach user space, so the
//! `None` arm is only a defensive fallback.

use crate::syscall_handlers::Context;

#[inline]
pub fn do_getpid() -> isize {
    match crate::process::current_process() {
        Some(process) => process.pid().0 as isize,
        None => -(libc::EPERM as isize),
    }
}

#[inline]
pub fn handle_context(_ctx: &Context) -> usize {
    do_getpid() as usize
}
