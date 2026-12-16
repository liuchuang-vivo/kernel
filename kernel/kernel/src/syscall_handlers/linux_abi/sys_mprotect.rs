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

const PROT_READ: usize = 0x1;
const PROT_WRITE: usize = 0x2;
const PROT_EXEC: usize = 0x4;
const PROT_MASK: usize = PROT_READ | PROT_WRITE | PROT_EXEC;

#[inline]
pub fn do_mprotect(addr: usize, length: usize, prot: usize) -> isize {
    use crate::mm::MemFlags;

    let Some(process) = crate::process::current_process() else {
        return -(libc::EPERM as isize);
    };
    if prot & !PROT_MASK != 0 || prot & (PROT_WRITE | PROT_EXEC) == (PROT_WRITE | PROT_EXEC) {
        return -(libc::EINVAL as isize);
    }
    let mut mem_flags = MemFlags::USER;
    if prot & (PROT_READ | PROT_WRITE | PROT_EXEC) != 0 {
        // AArch64 user mappings require READ for writable or executable leaves.
        mem_flags |= MemFlags::READ;
    }
    if prot & PROT_WRITE != 0 {
        mem_flags |= MemFlags::WRITE;
    }
    if prot & PROT_EXEC != 0 {
        mem_flags |= MemFlags::EXECUTE;
    }
    match process.address_space().mprotect(addr, length, mem_flags) {
        Ok(()) => 0,
        Err(error) => error.to_errno() as isize,
    }
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, addr, usize);
    map_args!(ctx.args, 1, length, usize);
    map_args!(ctx.args, 2, prot, usize);
    do_mprotect(addr, length, prot) as usize
}
