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

//! Linux `struct stat` (asm-generic, shared by aarch64 and riscv64) and `fstat`.
//!
//! The in-tree `libc` builds for the newlib target, whose `libc::stat` has a
//! different layout, so the Linux ABI one uses explicit primitive types
//! (`libc::dev_t`/`ino_t`/`nlink_t`/`uid_t`/`gid_t` are `c_ushort` here).

use crate::{syscall_handlers::Context, vfs::FileAttr};
use core::{
    ffi::{c_int, c_void},
    time::Duration,
};

/// Preferred `st_blksize` when a filesystem leaves it unset (tmpfs passes 0).
const DEFAULT_BLKSIZE: usize = 4096;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
struct LinuxStat {
    st_dev: u64,
    st_ino: u64,
    st_mode: u32,
    st_nlink: u32,
    st_uid: u32,
    st_gid: u32,
    st_rdev: u64,
    __pad1: u64,
    st_size: i64,
    st_blksize: i32,
    __pad2: i32,
    st_blocks: i64,
    st_atime: i64,
    st_atime_nsec: i64,
    st_mtime: i64,
    st_mtime_nsec: i64,
    st_ctime: i64,
    st_ctime_nsec: i64,
    __unused: [u32; 2],
}

crate::static_assert!(core::mem::size_of::<LinuxStat>() == 128);
crate::static_assert!(core::mem::align_of::<LinuxStat>() == 8);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_dev) == 0);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_ino) == 8);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_mode) == 16);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_nlink) == 20);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_uid) == 24);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_gid) == 28);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_rdev) == 32);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_size) == 48);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_blksize) == 56);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_blocks) == 64);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_atime) == 72);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_atime_nsec) == 80);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_mtime) == 88);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_mtime_nsec) == 96);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_ctime) == 104);
crate::static_assert!(core::mem::offset_of!(LinuxStat, st_ctime_nsec) == 112);

impl LinuxStat {
    /// The filled struct as the exact 128 bytes a Linux user space expects.
    fn as_bytes(&self) -> &[u8] {
        unsafe {
            core::slice::from_raw_parts(
                self as *const LinuxStat as *const u8,
                core::mem::size_of::<LinuxStat>(),
            )
        }
    }
}

fn split_time(time: Duration) -> (i64, i64) {
    (time.as_secs() as i64, i64::from(time.subsec_nanos()))
}

/// `attr.mode` already carries the `S_IF*` file-type bits, whose values match
/// Linux's, so the mode is passed through unchanged.
impl From<&FileAttr> for LinuxStat {
    fn from(attr: &FileAttr) -> Self {
        let blk_size = if attr.blk_size == 0 {
            DEFAULT_BLKSIZE
        } else {
            attr.blk_size
        };
        let (st_atime, st_atime_nsec) = split_time(attr.atime);
        let (st_mtime, st_mtime_nsec) = split_time(attr.mtime);
        let (st_ctime, st_ctime_nsec) = split_time(attr.ctime);
        Self {
            st_dev: attr.dev as u64,
            st_ino: attr.ino as u64,
            st_mode: attr.mode,
            st_nlink: attr.nlinks,
            st_uid: attr.uid,
            st_gid: attr.gid,
            st_rdev: attr.rdev as u64,
            __pad1: 0,
            st_size: attr.size as i64,
            st_blksize: i32::try_from(blk_size).unwrap_or(i32::MAX),
            __pad2: 0,
            // ext4's `blocks` already counts 512-byte sectors, which is the unit
            // `st_blocks` is defined in; scaling it by `blk_size / 512` again would
            // inflate it. tmpfs/fatfs count their own blocks instead and come out
            // low until `FileAttr` carries a single unit.
            st_blocks: attr.blocks as i64,
            st_atime,
            st_atime_nsec,
            st_mtime,
            st_mtime_nsec,
            st_ctime,
            st_ctime_nsec,
            __unused: [0; 2],
        }
    }
}

#[cfg(not(enable_vfs))]
pub fn do_fstat(_fd: c_int, _buf: *mut c_void) -> isize {
    -(libc::ENOSYS as isize)
}

#[cfg(enable_vfs)]
pub fn do_fstat(fd: c_int, buf: *mut c_void) -> isize {
    let Some(process) = crate::process::current_process() else {
        return -(libc::EPERM as isize);
    };
    let file_ops = process.fd_manager().irqsave_lock().get_file_ops(fd);
    let Some(file_ops) = file_ops else {
        return -(libc::EBADF as isize);
    };
    if buf.is_null() {
        return -(libc::EFAULT as isize);
    }
    let stat = LinuxStat::from(&file_ops.stat());
    let bytes = stat.as_bytes();
    match process.address_space().copy_to_user(buf as usize, bytes) {
        Ok(delivered) if delivered == bytes.len() => 0,
        Ok(_) | Err(_) => -(libc::EFAULT as isize),
    }
}

#[inline]
pub fn handle_context(ctx: &Context) -> usize {
    map_args!(ctx.args, 0, fd, c_int);
    map_args!(ctx.args, 1, buf, *mut c_void);
    do_fstat(fd, buf) as usize
}

#[cfg(test)]
mod tests {
    use super::*;
    use blueos_test_macro::test;

    fn attr() -> FileAttr {
        FileAttr {
            dev: 0x1234,
            ino: 18,
            size: 1_054_336,
            blk_size: 4096,
            blocks: 2064,
            atime: Duration::new(1_700_000_000, 123_456_789),
            mtime: Duration::new(1_700_000_001, 987_654_321),
            ctime: Duration::new(1_700_000_002, 1),
            mode: libc::S_IFREG | 0o755,
            nlinks: 1,
            uid: 1000,
            gid: 100,
            rdev: 0,
        }
    }

    #[test]
    fn regular_file_fields_survive_the_conversion() {
        let stat = LinuxStat::from(&attr());
        assert_eq!(stat.st_dev, 0x1234);
        assert_eq!(stat.st_ino, 18);
        assert_eq!(stat.st_mode, libc::S_IFREG | 0o755);
        assert_eq!(stat.st_nlink, 1);
        assert_eq!(stat.st_uid, 1000);
        assert_eq!(stat.st_gid, 100);
        assert_eq!(stat.st_rdev, 0);
        assert_eq!(stat.st_size, 1_054_336);
        assert_eq!(stat.st_blksize, 4096);
        assert_eq!(stat.st_blocks, 2064);
    }

    #[test]
    fn timestamps_keep_their_nanoseconds() {
        let stat = LinuxStat::from(&attr());
        assert_eq!(stat.st_atime, 1_700_000_000);
        assert_eq!(stat.st_atime_nsec, 123_456_789);
        assert_eq!(stat.st_mtime, 1_700_000_001);
        assert_eq!(stat.st_mtime_nsec, 987_654_321);
        assert_eq!(stat.st_ctime, 1_700_000_002);
        assert_eq!(stat.st_ctime_nsec, 1);
    }

    #[test]
    fn directory_mode_and_zero_block_size_are_reported_sensibly() {
        let mut attr = attr();
        attr.mode = libc::S_IFDIR | 0o755;
        attr.nlinks = 2;
        attr.size = 4096;
        attr.blk_size = 0; // tmpfs leaves this unset.
        attr.blocks = 1;
        let stat = LinuxStat::from(&attr);
        assert_eq!(stat.st_mode, libc::S_IFDIR | 0o755);
        assert_eq!(stat.st_nlink, 2);
        assert_eq!(stat.st_size, 4096);
        assert_eq!(stat.st_blksize, DEFAULT_BLKSIZE as i32);
        assert_eq!(stat.st_blocks, 1);
    }

    #[test]
    fn device_numbers_and_padding_are_zeroed() {
        let mut attr = attr();
        attr.mode = libc::S_IFCHR | 0o666;
        attr.rdev = 0x0501;
        let stat = LinuxStat::from(&attr);
        assert_eq!(stat.st_mode, libc::S_IFCHR | 0o666);
        assert_eq!(stat.st_rdev, 0x0501);
        // Every padding byte must be zero, not whatever was on the stack.
        let bytes = stat.as_bytes();
        assert_eq!(bytes.len(), 128);
        assert!(bytes[40..48].iter().all(|b| *b == 0)); // __pad1
        assert!(bytes[60..64].iter().all(|b| *b == 0)); // __pad2
        assert!(bytes[120..128].iter().all(|b| *b == 0)); // __unused
    }

    #[test]
    fn as_bytes_lays_out_the_linux_offsets() {
        let stat = LinuxStat::from(&attr());
        let bytes = stat.as_bytes();
        assert_eq!(
            u64::from_ne_bytes(bytes[0..8].try_into().unwrap()),
            stat.st_dev
        );
        assert_eq!(
            u32::from_ne_bytes(bytes[16..20].try_into().unwrap()),
            stat.st_mode
        );
        assert_eq!(
            i64::from_ne_bytes(bytes[48..56].try_into().unwrap()),
            stat.st_size
        );
        assert_eq!(
            i32::from_ne_bytes(bytes[56..60].try_into().unwrap()),
            stat.st_blksize
        );
        assert_eq!(
            i64::from_ne_bytes(bytes[64..72].try_into().unwrap()),
            stat.st_blocks
        );
        assert_eq!(
            i64::from_ne_bytes(bytes[104..112].try_into().unwrap()),
            stat.st_ctime
        );
    }
}
