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

const UIO_MAXIOV: usize = 1024;

/// Linux asm-generic `struct iovec` on the supported 64-bit targets. Keep the
/// layout explicit instead of using the newlib-oriented in-tree libc types.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct LinuxIovec {
    iov_base: usize,
    iov_len: usize,
}

crate::static_assert!(core::mem::size_of::<LinuxIovec>() == 16);
crate::static_assert!(core::mem::align_of::<LinuxIovec>() == 8);
crate::static_assert!(core::mem::offset_of!(LinuxIovec, iov_base) == 0);
crate::static_assert!(core::mem::offset_of!(LinuxIovec, iov_len) == 8);

impl LinuxIovec {
    fn as_mut_bytes(&mut self) -> &mut [u8] {
        // SAFETY: the kernel-owned object is valid for writes of all its bytes.
        unsafe {
            core::slice::from_raw_parts_mut(
                self as *mut Self as *mut u8,
                core::mem::size_of::<Self>(),
            )
        }
    }
}

#[cfg(enable_vfs)]
fn import_iovecs(
    process: &crate::process::Process,
    iov: *const c_void,
    iovcnt: usize,
) -> Result<alloc::vec::Vec<LinuxIovec>, isize> {
    use super::sys_write::{copy_iovec, MAX_RW_COUNT};
    use alloc::vec::Vec;

    let Some(bytes_len) = iovcnt.checked_mul(core::mem::size_of::<LinuxIovec>()) else {
        return Err(-(libc::EINVAL as isize));
    };
    if iov.is_null() || (iov as usize).checked_add(bytes_len).is_none() {
        return Err(-(libc::EFAULT as isize));
    }
    let mut bytes = Vec::new();
    if bytes.try_reserve_exact(bytes_len).is_err() {
        return Err(-(libc::ENOMEM as isize));
    }
    bytes.resize(bytes_len, 0);
    // A descriptor array is control data: a partial import must not lead to a
    // prefix of the vectors being written.
    copy_iovec(process, iov as usize, &mut bytes)?;

    let mut iovecs = Vec::new();
    if iovecs.try_reserve_exact(iovcnt).is_err() {
        return Err(-(libc::ENOMEM as isize));
    }
    let mut total = 0usize;
    for bytes in bytes.chunks_exact(core::mem::size_of::<LinuxIovec>()) {
        let mut entry = LinuxIovec::default();
        // Copy into an aligned object rather than casting an arbitrary byte
        // buffer to `*const LinuxIovec` and possibly creating a misaligned ref.
        entry.as_mut_bytes().copy_from_slice(bytes);
        if entry.iov_len == 0 {
            iovecs.push(entry);
            continue;
        }
        if entry.iov_base == 0 || entry.iov_base.checked_add(entry.iov_len).is_none() {
            return Err(-(libc::EFAULT as isize));
        }
        total = match total.checked_add(entry.iov_len) {
            Some(total) if total <= MAX_RW_COUNT => total,
            _ => return Err(-(libc::EINVAL as isize)),
        };
        iovecs.push(entry);
    }
    Ok(iovecs)
}

#[cfg(not(enable_vfs))]
pub fn do_writev(_fd: c_int, _iov: *const c_void, _iovcnt: c_int) -> isize {
    -(libc::ENOSYS as isize)
}

#[cfg(enable_vfs)]
pub fn do_writev(fd: c_int, iov: *const c_void, iovcnt: c_int) -> isize {
    use super::sys_write::{write_ranges, WriteFile};

    let Some(process) = crate::process::current_process() else {
        return -(libc::EPERM as isize);
    };
    let file = match WriteFile::open(&process, fd) {
        Ok(file) => file,
        Err(error) => return error,
    };
    if iovcnt < 0 || iovcnt as usize > UIO_MAXIOV {
        return -(libc::EINVAL as isize);
    }
    if iovcnt == 0 {
        return 0;
    }
    let iovecs = match import_iovecs(&process, iov, iovcnt as usize) {
        Ok(iovecs) => iovecs,
        Err(error) => return error,
    };
    // Each File::write has its own offset critical section. This bounded
    // implementation therefore does not yet provide whole-vector atomicity.
    write_ranges(
        &process,
        &file,
        iovecs
            .iter()
            .filter(|entry| entry.iov_len != 0)
            .map(|entry| (entry.iov_base, entry.iov_len)),
    )
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, fd, c_int);
    map_args!(ctx.args, 1, iov, *const c_void);
    map_args!(ctx.args, 2, iovcnt, c_int);
    do_writev(fd, iov, iovcnt) as usize
}

#[cfg(all(test, enable_vfs))]
mod tests {
    use super::*;
    use blueos_test_macro::test;

    #[test]
    fn import_iovecs_validates_before_returning_ranges() {
        use crate::{
            mm::MemFlags,
            process::{Pid, Process},
        };
        use alloc::sync::{Arc, Weak};

        let process = Process::new(Pid(0), Weak::new()).unwrap();
        let page = crate::mm::address_space::MMAP_MIN_DEFAULT;
        let descriptors = process.address_space().user_end() - page;
        let data = descriptors - page;
        process
            .address_space()
            .reserve_anonymous(data, descriptors + page, MemFlags::USER | MemFlags::READ)
            .unwrap();
        process
            .address_space()
            .populate_anonymous(descriptors, page, &[])
            .unwrap();
        process
            .address_space()
            .populate_anonymous(data, page, b"abcdef")
            .unwrap();
        let mut source = [
            LinuxIovec {
                iov_base: data,
                iov_len: 3,
            },
            LinuxIovec {
                iov_base: 0,
                iov_len: 0,
            },
            LinuxIovec {
                iov_base: data + 3,
                iov_len: 3,
            },
        ];
        let bytes = unsafe {
            core::slice::from_raw_parts(
                source.as_ptr() as *const u8,
                core::mem::size_of_val(&source),
            )
        };
        process
            .address_space()
            .populate_anonymous(descriptors, page, bytes)
            .unwrap();
        let imported = import_iovecs(&process, descriptors as *const c_void, source.len()).unwrap();
        assert_eq!(imported.len(), 3);
        assert_eq!(imported[0].iov_len, 3);
        assert_eq!(imported[1].iov_len, 0);
        assert_eq!(imported[2].iov_base, data + 3);

        source[1].iov_len = 1;
        let bytes = unsafe {
            core::slice::from_raw_parts(
                source.as_ptr() as *const u8,
                core::mem::size_of_val(&source),
            )
        };
        process
            .address_space()
            .populate_anonymous(descriptors, page, bytes)
            .unwrap();
        assert_eq!(
            import_iovecs(&process, descriptors as *const c_void, source.len()).unwrap_err(),
            -(libc::EFAULT as isize)
        );
    }

    #[test]
    fn writev_combines_nonzero_ranges_and_skips_empty_entries() {
        use super::super::sys_write::tests::{Fixture, PAGE};
        use core::ffi::c_char;

        const PATH: *const c_char = c"/linux-writev-test".as_ptr();
        let fixture = Fixture::new(libc::O_RDWR, PATH);
        // Keep the descriptor array and source data in separate pages.
        fixture
            .process
            .address_space()
            .populate_anonymous(fixture.start, PAGE, b"abcdef")
            .unwrap();
        let data = fixture.start;
        let entries = [
            LinuxIovec {
                iov_base: data,
                iov_len: 3,
            },
            LinuxIovec {
                iov_base: 0,
                iov_len: 0,
            },
            LinuxIovec {
                iov_base: data + 3,
                iov_len: 3,
            },
        ];
        let bytes = unsafe {
            core::slice::from_raw_parts(
                entries.as_ptr() as *const u8,
                core::mem::size_of_val(&entries),
            )
        };
        fixture
            .process
            .address_space()
            .populate_anonymous(fixture.start + PAGE, PAGE, bytes)
            .unwrap();
        let descriptors = (fixture.start + PAGE) as *const c_void;
        assert_eq!(do_writev(fixture.fd, descriptors, 3), 6);
        assert_eq!(fixture.contents(6), b"abcdef");
        assert_eq!(do_writev(fixture.fd, core::ptr::null(), 0), 0);
        assert_eq!(
            do_writev(fixture.fd, core::ptr::null(), -1),
            -(libc::EINVAL as isize)
        );
        assert_eq!(
            do_writev(fixture.fd, core::ptr::null(), UIO_MAXIOV as c_int + 1),
            -(libc::EINVAL as isize)
        );
    }

    #[test]
    fn linux_iovec_round_trips_its_bytes() {
        let original = LinuxIovec {
            iov_base: 0x1234_5678,
            iov_len: 0x9abc_def0,
        };
        let bytes = unsafe {
            core::slice::from_raw_parts(
                &original as *const LinuxIovec as *const u8,
                core::mem::size_of::<LinuxIovec>(),
            )
        };
        let mut copied = LinuxIovec::default();
        copied.as_mut_bytes().copy_from_slice(bytes);
        assert_eq!(copied.iov_base, original.iov_base);
        assert_eq!(copied.iov_len, original.iov_len);
    }
}
