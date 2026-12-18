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
use core::ffi::{c_int, c_void};

/// Linux caps a single read at `MAX_RW_COUNT`, keeping the result inside
/// `ssize_t` and the kernel bounce buffer bounded.
const MAX_RW_COUNT: usize = 0x7fff_f000;

/// Size of the kernel bounce buffer. Every chunk bounds how long the
/// address-space lock, and with it the interrupt-off window, stays held while
/// bytes are handed to the user.
const CHUNK: usize = 64 * 1024;

#[cfg(not(enable_vfs))]
pub fn do_read(_fd: c_int, _buf: *mut c_void, _count: usize) -> isize {
    -(libc::ENOSYS as isize)
}

#[cfg(enable_vfs)]
pub fn do_read(fd: c_int, buf: *mut c_void, count: usize) -> isize {
    use crate::vfs::{File, FileOps};

    let Some(process) = crate::process::current_process() else {
        return -(libc::EPERM as isize);
    };
    // Hold the fd table only long enough to clone the file reference: the VFS
    // read below may block and must not run with interrupts off.
    let file_ops = process.fd_manager().irqsave_lock().get_file_ops(fd);
    let Some(file_ops) = file_ops else {
        return -(libc::EBADF as isize);
    };
    // A socket copies straight into the user pointer, so it cannot be fed a
    // kernel bounce buffer.
    let Some(file) = file_ops.as_ref().downcast_ref::<File>() else {
        return -(libc::ENOSYS as isize);
    };
    if !file.access_mode().is_readable() {
        return -(libc::EBADF as isize);
    }
    if count == 0 {
        return 0;
    }
    if buf.is_null() {
        return -(libc::EFAULT as isize);
    }
    let destination = buf as usize;
    let want = count.min(MAX_RW_COUNT);
    if destination.checked_add(want).is_none() {
        return -(libc::EFAULT as isize);
    }
    let chunk = CHUNK.min(want);
    let mut bounce = alloc::vec::Vec::new();
    if bounce.try_reserve_exact(chunk).is_err() {
        return -(libc::ENOMEM as isize);
    }
    bounce.resize(chunk, 0);

    let aspace = process.address_space();
    let mut done = 0;
    while done < want {
        let len = chunk.min(want - done);
        match file.read(&mut bounce[..len]) {
            Ok(0) => break,
            Ok(read) => {
                match aspace.copy_to_user(destination + done, &bounce[..read]) {
                    Ok(delivered) => {
                        done += delivered;
                        // A short read means the backend has no more bytes ready
                        // (EOF, or a character device such as a TTY that returns
                        // one committed line). Do not issue another backend read:
                        // it would block this syscall waiting for more input
                        // instead of returning the bytes already obtained.
                        if read < len || delivered < read {
                            break;
                        }
                    }
                    Err(_) => {
                        return if done > 0 {
                            done as isize
                        } else {
                            -(libc::EFAULT as isize)
                        };
                    }
                }
            }
            Err(error) => {
                return if done > 0 {
                    done as isize
                } else {
                    error.to_errno() as isize
                };
            }
        }
    }
    done as isize
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, fd, c_int);
    map_args!(ctx.args, 1, buf, *mut c_void);
    map_args!(ctx.args, 2, count, usize);
    do_read(fd, buf, count) as usize
}
