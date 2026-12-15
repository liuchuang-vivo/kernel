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

/// Linux caps a single write at `MAX_RW_COUNT`, keeping the result inside
/// `ssize_t` and the kernel bounce buffer bounded.
pub(super) const MAX_RW_COUNT: usize = 0x7fff_f000;

/// Size of the kernel bounce buffer. Every chunk bounds how long the
/// address-space lock, and with it the interrupt-off window, stays held while
/// bytes are copied from the user.
pub(super) const CHUNK: usize = 64 * 1024;

#[cfg(enable_vfs)]
pub(super) struct WriteFile {
    ops: alloc::sync::Arc<dyn crate::vfs::FileOps>,
}

#[cfg(enable_vfs)]
impl WriteFile {
    /// Clone the descriptor under the fd-table lock, but return before any VFS
    /// operation that could block with interrupts disabled.
    pub(super) fn open(process: &crate::process::Process, fd: c_int) -> Result<Self, isize> {
        let file_ops = process.fd_manager().irqsave_lock().get_file_ops(fd);
        let Some(file_ops) = file_ops else {
            return Err(-(libc::EBADF as isize));
        };
        // A socket treats its slice as a user address, so it cannot be fed a
        // kernel bounce buffer.
        let Some(file) = file_ops.as_ref().downcast_ref::<crate::vfs::File>() else {
            return Err(-(libc::ENOSYS as isize));
        };
        if !file.access_mode().is_writable() {
            return Err(-(libc::EBADF as isize));
        }
        Ok(Self { ops: file_ops })
    }

    fn file(&self) -> &crate::vfs::File {
        self.ops
            .as_ref()
            .downcast_ref()
            .expect("WriteFile::open checked the concrete file type")
    }
}

#[cfg(enable_vfs)]
pub(super) fn copy_iovec(
    process: &crate::process::Process,
    source: usize,
    dst: &mut [u8],
) -> Result<(), isize> {
    match process.address_space().copy_from_user(source, dst) {
        Ok(copied) if copied == dst.len() => Ok(()),
        Ok(_) | Err(_) => Err(-(libc::EFAULT as isize)),
    }
}

/// Write one contiguous user range. A partial copy is written before stopping;
/// errors after a successful prefix are hidden by the returned byte count.
#[cfg(enable_vfs)]
pub(super) fn write_range(
    process: &crate::process::Process,
    file: &WriteFile,
    source: usize,
    len: usize,
    bounce: &mut [u8],
) -> Result<usize, isize> {
    debug_assert!(!bounce.is_empty());
    let mut done = 0;
    while done < len {
        let want = bounce.len().min(len - done);
        let copied = match process
            .address_space()
            .copy_from_user(source + done, &mut bounce[..want])
        {
            // A copy failure only matters before anything was written: once a
            // prefix reached the file, Linux reports that prefix as success.
            Err(error) => {
                return if done > 0 {
                    Ok(done)
                } else {
                    Err(-(match error {
                        crate::mm::page_fault::UserFaultError::OutOfMemory => libc::ENOMEM,
                        _ => libc::EFAULT,
                    } as isize))
                };
            }
            Ok(copied) => copied,
        };
        if copied == 0 {
            break;
        }
        match crate::vfs::FileOps::write(file.file(), &bounce[..copied]) {
            Ok(0) => break,
            Ok(written) => {
                // A broken backend must not make the next user pointer escape
                // the range validated by the caller.
                if written > copied {
                    return Err(-(libc::EIO as isize));
                }
                done += written;
                // Stop on a short backend write, and on a short user copy: the
                // next page is past the validated range, so retrying is futile.
                if written < copied || copied < want {
                    break;
                }
            }
            Err(error) => {
                return if done > 0 {
                    Ok(done)
                } else {
                    Err(error.to_errno() as isize)
                };
            }
        }
    }
    Ok(done)
}

#[cfg(enable_vfs)]
pub(super) fn write_ranges<I>(
    process: &crate::process::Process,
    file: &WriteFile,
    ranges: I,
) -> isize
where
    I: IntoIterator<Item = (usize, usize)>,
{
    let mut total = 0;
    let mut ranges = ranges.into_iter().peekable();
    // A vector of empty entries writes nothing without allocating a buffer.
    let Some(&(_, first_len)) = ranges.peek() else {
        return 0;
    };
    // A short write still validates the first range, but sizes the bounce
    // buffer to it instead of always reserving a whole chunk.
    let capacity = CHUNK.min(first_len);
    let mut bounce = alloc::vec::Vec::new();
    if bounce.try_reserve_exact(capacity).is_err() {
        return -(libc::ENOMEM as isize);
    }
    bounce.resize(capacity, 0);

    for (source, len) in ranges {
        match write_range(process, file, source, len, &mut bounce) {
            Ok(written) => {
                total += written;
                if written < len {
                    break;
                }
            }
            Err(error) => {
                return if total > 0 { total as isize } else { error };
            }
        }
    }
    total as isize
}

#[cfg(not(enable_vfs))]
pub fn do_write(_fd: c_int, _buf: *const c_void, _count: usize) -> isize {
    -(libc::ENOSYS as isize)
}

#[cfg(enable_vfs)]
pub fn do_write(fd: c_int, buf: *const c_void, count: usize) -> isize {
    let Some(process) = crate::process::current_process() else {
        return -(libc::EPERM as isize);
    };
    let file = match WriteFile::open(&process, fd) {
        Ok(file) => file,
        Err(error) => return error,
    };
    if count == 0 {
        return 0;
    }
    if buf.is_null() {
        return -(libc::EFAULT as isize);
    }
    let source = buf as usize;
    let want = count.min(MAX_RW_COUNT);
    if source.checked_add(want).is_none() {
        return -(libc::EFAULT as isize);
    }
    write_ranges(&process, &file, [(source, want)])
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, fd, c_int);
    map_args!(ctx.args, 1, buf, *const c_void);
    map_args!(ctx.args, 2, count, usize);
    do_write(fd, buf, count) as usize
}

#[cfg(all(test, enable_vfs))]
pub(super) mod tests {
    use super::*;
    use crate::{mm::MemFlags, process::current_process, vfs::syscalls};
    use alloc::vec::Vec;
    use blueos_test_macro::test;
    use core::ffi::c_char;

    pub(in crate::syscall_handlers::linux_abi) const PAGE: usize =
        crate::mm::address_space::MMAP_MIN_DEFAULT;
    const PAGES: usize = 17;
    const LARGE_PATH: *const c_char = c"/linux-write-large-test".as_ptr();
    const PREFIX_PATH: *const c_char = c"/linux-write-prefix-test".as_ptr();
    const FD_PATH: *const c_char = c"/linux-write-fd-test".as_ptr();

    /// A read-write file on the mounted rootfs plus a mapped user source range.
    pub(in crate::syscall_handlers::linux_abi) struct Fixture {
        pub(in crate::syscall_handlers::linux_abi) process:
            alloc::sync::Arc<crate::process::Process>,
        pub(in crate::syscall_handlers::linux_abi) fd: c_int,
        pub(in crate::syscall_handlers::linux_abi) start: usize,
        path: *const c_char,
        pages: usize,
    }

    impl Fixture {
        pub(in crate::syscall_handlers::linux_abi) fn new(flags: c_int, path: *const c_char) -> Self {
            Self::with_pages(flags, path, PAGES)
        }

        fn with_pages(flags: c_int, path: *const c_char, pages: usize) -> Self {
            let process = current_process().unwrap();
            let fd = syscalls::open(path, flags | libc::O_CREAT, 0o600);
            assert!(fd >= 0);
            let start = process.address_space().user_end() - (PAGES + 2) * PAGE;
            process
                .address_space()
                .reserve_anonymous(start, start + pages * PAGE, MemFlags::USER | MemFlags::READ)
                .unwrap();
            process
                .address_space()
                .populate_anonymous(start, pages * PAGE, &[])
                .unwrap();
            Self {
                process,
                fd,
                start,
                path,
                pages,
            }
        }

        pub(in crate::syscall_handlers::linux_abi) fn populate(&self, bytes: &[u8]) {
            let len = bytes.len().min(self.pages * PAGE);
            self.process
                .address_space()
                .populate_anonymous(self.start, self.pages * PAGE, &bytes[..len])
                .unwrap();
        }

        pub(in crate::syscall_handlers::linux_abi) fn contents(&self, len: usize) -> Vec<u8> {
            assert_eq!(syscalls::lseek(self.fd, 0, libc::SEEK_SET), 0);
            let mut actual = Vec::new();
            actual.try_reserve_exact(len).unwrap();
            actual.resize(len, 0);
            let read = syscalls::read(self.fd, actual.as_mut_ptr(), actual.len());
            assert_eq!(read, len as isize);
            actual
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) {
            self.process
                .address_space()
                .unmap_anonymous(self.start, self.pages * PAGE)
                .unwrap();
            assert_eq!(syscalls::close(self.fd), 0);
            assert_eq!(syscalls::unlink(self.path), 0);
        }
    }

    #[test]
    fn write_copies_across_pages_and_bounce_chunks() {
        let fixture = Fixture::new(libc::O_RDWR, LARGE_PATH);
        let len = CHUNK + PAGE / 2;
        let mut source = Vec::new();
        source.try_reserve_exact(len).unwrap();
        source.resize(len, 0);
        for (index, byte) in source.iter_mut().enumerate() {
            *byte = index as u8;
        }
        fixture.populate(&source);
        assert_eq!(do_write(fixture.fd, fixture.start as *const c_void, len), len as isize);
        assert_eq!(fixture.contents(len), source);
    }

    #[test]
    fn write_returns_the_prefix_before_a_bad_user_page() {
        let fixture = Fixture::with_pages(libc::O_RDWR, PREFIX_PATH, 2);
        // The write starts at the second page; the page just past the mapping
        // is the one that faults.
        fixture
            .process
            .address_space()
            .populate_anonymous(fixture.start + PAGE, PAGE, b"written")
            .unwrap();
        let source = fixture.start + PAGE;
        let written = do_write(fixture.fd, source as *const c_void, PAGE + 8);
        assert_eq!(written, PAGE as isize);
        assert_eq!(&fixture.contents(PAGE)[..7], b"written");
    }

    #[test]
    fn write_validates_fd_before_touching_the_buffer() {
        let fixture = Fixture::new(libc::O_RDONLY, FD_PATH);
        assert_eq!(do_write(-1, fixture.start as *const c_void, 1), -(libc::EBADF as isize));
        assert_eq!(do_write(fixture.fd, fixture.start as *const c_void, 1), -(libc::EBADF as isize));
        assert_eq!(do_write(fixture.fd, core::ptr::null(), 0), -(libc::EBADF as isize));
    }
}
