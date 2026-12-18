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

//! C API for VFS operations
use crate::{
    error::code,
    vfs::{
        dcache::Dcache,
        dirent::DirBufferReader,
        file::{File, FileAttr, FileOps, OpenFlags},
        fs::FileSystemInfo,
        inode_mode::{InodeFileType, InodeMode},
        mount, path,
        utils::SeekFrom,
    },
};
use alloc::{slice, string::String, sync::Arc};
use blueos_infra::no_let_underscore::IgnoreResult;
use core::{
    ffi::{c_char, c_int, c_ulong, c_void, CStr},
    mem::size_of,
    ptr::copy_nonoverlapping,
    time::Duration,
};
use log::{debug, error, warn};

/// Keep the owning process alive for as long as the descriptor table is locked.
macro_rules! current_fd {
    ($guard:pat, err: $err:expr_2021) => {
        #[cfg(enable_process)]
        let owner = match $crate::process::current_process() {
            Some(process) => process,
            None => return $err,
        };
        #[cfg(enable_process)]
        let table = owner.fd_manager();
        #[cfg(not(enable_process))]
        let table = match $crate::vfs::fd_manager::SHARED_FDS.get() {
            Some(table) => table,
            None => return $err,
        };
        let $guard = table.irqsave_lock();
    };
}
pub(crate) use current_fd;

fn fd_to_dcache(fd: c_int) -> Option<Arc<Dcache>> {
    current_fd!(fd_manager, err: None);
    fd_manager.get_dcache(fd)
}

pub fn mount(
    device_name: *const c_char,
    path: *const c_char,
    filesystemtype: *const c_char,
    _rwflag: c_ulong,
    _data: *const c_void,
) -> c_int {
    if path.is_null() || filesystemtype.is_null() {
        return -libc::EINVAL;
    }

    let target = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    let fs_type = match unsafe { CStr::from_ptr(filesystemtype).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    let device = if device_name.is_null() {
        None
    } else {
        match unsafe { CStr::from_ptr(device_name).to_str() } {
            Ok(s) => Some(s),
            Err(_) => return -libc::EINVAL,
        }
    };

    let Some(dir) = path::lookup_path(None, target) else {
        warn!("[mount] Invalid target path: {}", target);
        return -libc::EINVAL;
    };

    if dir.inode().type_() != InodeFileType::Directory {
        warn!("[mount] Target path is not a directory: {}", target);
        return -libc::ENOTDIR;
    }

    if dir.is_mount_point() {
        warn!("[mount] Target path already exists: {}", target);
        return -libc::EEXIST;
    }

    let fs = match mount::get_fs(fs_type, device.unwrap_or("")) {
        Some(fs) => fs,
        None => {
            warn!("[mount] Invalid filesystem type: {}", fs_type);
            return -libc::EINVAL;
        }
    };

    let root_dcache = Dcache::new(
        fs.root_inode(),
        dir.name(),
        dir.parent().unwrap().get_weak_ref(),
    );
    match root_dcache.mount(fs) {
        Ok(_) => {
            debug!("[mount] Successfully mounted {} at {}", fs_type, target);
            code::EOK.to_errno()
        }
        Err(e) => e.to_errno(),
    }
}

/// unmount a path
pub fn umount(path: *const c_char) -> c_int {
    if path.is_null() {
        return -libc::EINVAL;
    }

    let target = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    let Some(dir) = path::lookup_path(None, target) else {
        warn!("[unmount] Invalid target path: {}", target);
        return -libc::EINVAL;
    };

    match dir.unmount() {
        Ok(_) => {
            debug!("[unmount] Successfully unmounted {}", target);
            code::EOK.to_errno()
        }
        Err(e) => e.to_errno(),
    }
}

/// Open a file
pub fn open(path: *const c_char, flags: c_int, mode: libc::mode_t) -> c_int {
    if path.is_null() {
        return -libc::EINVAL;
    }

    let file_path = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };
    debug!(
        "[open] path = {}, flags = {}, mode = {:o}",
        file_path,
        flags_to_string(flags),
        mode
    );

    let file = {
        match path::open_path(file_path, flags, mode) {
            Ok(file) => Arc::new(file),
            Err(e) => return e.to_errno(),
        }
    };

    current_fd!(mut fd_manager, err: -libc::EBADF);
    let fd = fd_manager.alloc_fd(file);
    fd as i32
}

pub fn creat(path: *const c_char, mode: libc::mode_t) -> c_int {
    let flags = libc::O_CREAT | libc::O_WRONLY | libc::O_TRUNC;
    open(path, flags, mode)
}

/// Close a file descriptor
pub fn close(fd: i32) -> i32 {
    let file_ops = {
        current_fd!(mut fd_manager, err: -libc::EBADF);
        let entry = match fd_manager.get_file_ops(fd) {
            Some(entry) => entry,
            None => return -libc::EBADF,
        };
        fd_manager.free_fd(fd).ignore_result();
        entry
    };

    match file_ops.close() {
        Ok(_) => 0,
        Err(e) => e.to_errno(),
    }
}

/// Read from a file
pub fn read(fd: i32, buf: *mut u8, count: usize) -> isize {
    if buf.is_null() {
        return -libc::EINVAL as isize;
    }

    if count == 0 {
        return 0;
    }

    let file_ops = {
        current_fd!(fd_manager, err: -libc::EBADF as isize);
        match fd_manager.get_file_ops(fd) {
            Some(ops) => ops,
            None => return -libc::EBADF as isize,
        }
    };

    let slice = unsafe { slice::from_raw_parts_mut(buf, count) };
    match file_ops.read(slice) {
        Ok(n) => n as isize,
        Err(e) => e.to_errno() as isize,
    }
}

/// Write to a file
pub fn write(fd: i32, buf: *const u8, count: usize) -> isize {
    if buf.is_null() {
        return -libc::EINVAL as isize;
    }

    if count == 0 {
        return 0;
    }

    let file_ops = {
        current_fd!(fd_manager, err: -libc::EBADF as isize);
        match fd_manager.get_file_ops(fd) {
            Some(ops) => ops,
            None => return -libc::EBADF as isize,
        }
    };

    let slice = unsafe { slice::from_raw_parts(buf, count) };
    match file_ops.write(slice) {
        Ok(n) => n as isize,
        Err(e) => e.to_errno() as isize,
    }
}

pub fn ioctl(fd: c_int, request: c_ulong, arg: *mut c_void) -> c_int {
    let file_ops = {
        current_fd!(fd_manager, err: -libc::EBADF);
        match fd_manager.get_file_ops(fd) {
            Some(ops) => ops,
            None => return -libc::EBADF,
        }
    };

    let cmd = request as u32;
    match file_ops.ioctl(cmd, arg as usize) {
        Ok(ret) => ret,
        Err(e) => e.to_errno(),
    }
}

/// Seek in a file
pub fn lseek(fd: i32, offset: i64, whence: i32) -> i64 {
    let seek_from = match whence {
        0 => {
            if offset < 0 {
                return -libc::EINVAL as i64;
            }
            SeekFrom::Start(offset as u64)
        }
        1 => SeekFrom::Current(offset),
        2 => SeekFrom::End(offset),
        _ => return -libc::EINVAL as i64,
    };

    let file_ops = {
        current_fd!(fd_manager, err: -libc::EBADF as i64);
        match fd_manager.get_file_ops(fd) {
            Some(ops) => ops,
            None => return -libc::EBADF as i64,
        }
    };

    match file_ops.seek(seek_from) {
        Ok(n) => n as i64,
        Err(e) => e.to_errno() as i64,
    }
}

pub fn truncate(path: *const c_char, length: libc::off_t) -> c_int {
    if path.is_null() {
        return -libc::EINVAL;
    }

    let file_path = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };
    debug!("truncate: path = {}, length = {}", file_path, length);

    let file = match path::lookup_path(None, file_path) {
        Some(entry) => entry,
        None => return -libc::EINVAL,
    };
    match file.resize(length as usize) {
        Ok(_) => 0,
        Err(e) => e.to_errno(),
    }
}

pub fn ftruncate(fd: i32, length: libc::off_t) -> c_int {
    debug!("ftruncate: fd = {}, length = {}", fd, length);

    let file_ops = {
        current_fd!(fd_manager, err: -libc::EBADF);
        match fd_manager.get_file_ops(fd) {
            Some(ops) => ops,
            None => return -libc::EBADF,
        }
    };

    match file_ops.resize(length as usize) {
        Ok(_) => 0,
        Err(e) => e.to_errno(),
    }
}

/// Duplicate `fd` into the lowest available descriptor.
pub fn dup(fd: c_int) -> c_int {
    dup_at_least(fd, 0, false)
}

fn dup_at_least(fd: c_int, minfd: c_int, close_on_exec: bool) -> c_int {
    let (access_mode, flags, dcache) = {
        current_fd!(fd_manager, err: -libc::EBADF);
        match fd_manager.dup_file(fd, close_on_exec) {
            Ok(spec) => spec,
            Err(err) => return err.to_errno(),
        }
    };
    let file = match File::new(dcache, access_mode, flags) {
        Ok(file) => Arc::new(file),
        Err(err) => return err.to_errno(),
    };
    current_fd!(mut fd_manager, err: -libc::EBADF);
    let (newfd, replaced) = fd_manager.install_dup(minfd.max(0) as usize, file);
    debug_assert!(replaced.is_none());
    newfd
}

/// Duplicate `oldfd` into exactly `newfd`, replacing it if it is already open.
pub fn dup2(oldfd: c_int, newfd: c_int) -> c_int {
    if oldfd == newfd {
        let valid = {
            current_fd!(fd_manager, err: -libc::EBADF);
            fd_manager.is_valid_fd(oldfd)
        };
        return if valid { newfd } else { -libc::EBADF };
    }
    dup3(oldfd, newfd, 0)
}

/// Linux `dup3`, also used by libc to implement `dup2` on aarch64/riscv64.
pub fn dup3(oldfd: c_int, newfd: c_int, flags: c_int) -> c_int {
    if flags & !libc::O_CLOEXEC != 0 {
        return -libc::EINVAL;
    }
    // Unlike POSIX dup2, Linux dup3 rejects the same descriptors.
    if oldfd == newfd {
        return -libc::EINVAL;
    }
    if newfd < 0 {
        return -libc::EBADF;
    }

    let close_on_exec = flags & libc::O_CLOEXEC != 0;
    let (access_mode, open_flags, dcache) = {
        current_fd!(fd_manager, err: -libc::EBADF);
        match fd_manager.dup_file(oldfd, close_on_exec) {
            Ok(spec) => spec,
            Err(err) => return err.to_errno(),
        }
    };
    let file = match File::new(dcache, access_mode, open_flags) {
        Ok(file) => Arc::new(file),
        Err(err) => return err.to_errno(),
    };
    let replaced = {
        current_fd!(mut fd_manager, err: -libc::EBADF);
        let (_, replaced) = fd_manager.install_dup_at(newfd, file);
        replaced
    };

    if let Some(file) = replaced {
        file.close().ignore_result();
    }
    newfd
}

pub fn fcntl(fd: i32, cmd: c_int, args: usize) -> c_int {
    debug!("fcntl: fd = {}, cmd = {}, args = {}", fd, cmd, args);
    const FD_CLOEXEC: c_int = 1;

    match cmd {
        libc::F_DUPFD => dup_at_least(fd, args as c_int, false),
        libc::F_DUPFD_CLOEXEC => dup_at_least(fd, args as c_int, true),
        libc::F_GETFD => {
            current_fd!(fd_manager, err: -libc::EBADF);
            let fd_entry = match fd_manager.get_file_ops(fd) {
                Some(entry) => entry,
                None => return -libc::EBADF,
            };
            if fd_entry.flags().contains(OpenFlags::O_CLOEXEC) {
                FD_CLOEXEC
            } else {
                0
            }
        }
        libc::F_SETFD => {
            let flags = args as c_int;
            if flags & !FD_CLOEXEC != 0 {
                return -libc::ENOSYS;
            }

            let is_cloexec = (args as c_int) & FD_CLOEXEC != 0;

            current_fd!(fd_manager, err: -libc::EBADF);
            let fd_entry = match fd_manager.get_file_ops(fd) {
                Some(entry) => entry,
                None => return -libc::EBADF,
            };
            if is_cloexec {
                fd_entry.set_flags(fd_entry.flags() | OpenFlags::O_CLOEXEC);
            } else {
                fd_entry.set_flags(fd_entry.flags() & !OpenFlags::O_CLOEXEC);
            }
            0
        }
        libc::F_GETFL => {
            current_fd!(fd_manager, err: -libc::EBADF);
            let fd_entry = match fd_manager.get_file_ops(fd) {
                Some(entry) => entry,
                None => return -libc::EBADF,
            };
            fd_entry.flags().bits() as c_int
        }
        libc::F_SETFL => {
            // this operation can change only O_NONBLOCK for now
            current_fd!(fd_manager, err: -libc::EBADF);
            let fd_entry = match fd_manager.get_file_ops(fd) {
                Some(entry) => entry,
                None => return -libc::EBADF,
            };

            let oflags = args as c_int;
            if oflags & libc::O_NONBLOCK == 0 {
                fd_entry.set_flags(fd_entry.flags() & !OpenFlags::O_NONBLOCK);
            } else {
                fd_entry.set_flags(fd_entry.flags() | OpenFlags::O_NONBLOCK);
            }
            0
        }

        _ => -libc::ENOSYS,
    }
}

pub fn link(old_path: *const c_char, new_path: *const c_char) -> c_int {
    if old_path.is_null() || new_path.is_null() {
        return -libc::EINVAL;
    }

    let old_path = match unsafe { CStr::from_ptr(old_path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::ENOENT,
    };

    let new_path = match unsafe { CStr::from_ptr(new_path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    if old_path.ends_with('/') {
        warn!("[link] Cannot link to a directory: {}", old_path);
        return -libc::EPERM;
    }

    if new_path.ends_with('/') {
        warn!("[link] new path is a directory: {}", new_path);
        return -libc::ENOENT;
    }

    let old_dentry = match path::lookup_path(None, old_path) {
        Some(dentry) => dentry,
        None => return -libc::ENOENT,
    };
    let (new_dir, new_name) = match path::find_parent_and_name(new_path) {
        Some(result) => result,
        None => return -libc::ENOENT,
    };

    match new_dir.link(&old_dentry, new_name) {
        Ok(_) => 0,
        Err(e) => e.to_errno(),
    }
}

pub fn rename(old_path: *const c_char, new_path: *const c_char) -> c_int {
    if old_path.is_null() || new_path.is_null() {
        return -libc::EINVAL;
    }

    let old_path = match unsafe { CStr::from_ptr(old_path).to_str() } {
        Ok(path) => path,
        Err(_) => return -libc::EINVAL,
    };
    let new_path = match unsafe { CStr::from_ptr(new_path).to_str() } {
        Ok(path) => path,
        Err(_) => return -libc::EINVAL,
    };

    let (old_dir, old_name) = match path::find_parent_and_name(old_path) {
        Some(result) => result,
        None => return -libc::ENOENT,
    };
    let (new_dir, new_name) = match path::find_parent_and_name(new_path) {
        Some(result) => result,
        None => return -libc::ENOENT,
    };

    debug!("[rename] {} -> {}", old_path, new_path);
    match old_dir.rename(old_name, &new_dir, new_name) {
        Ok(()) => 0,
        Err(error) => error.to_errno(),
    }
}

pub fn unlink(path: *const c_char) -> c_int {
    if path.is_null() {
        return -libc::EINVAL;
    }

    let file_path = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    if file_path.ends_with('/') {
        warn!("[unlink] Cannot unlink a directory: {}", file_path);
        return -libc::EISDIR;
    }

    let Some((dir, name)) = path::find_parent_and_name(file_path) else {
        warn!("[unlink] Invalid path: {}", file_path);
        return -libc::EINVAL;
    };

    debug!("[unlink] file_path = {}", file_path);

    match dir.unlink(name) {
        Ok(_) => 0,
        Err(e) => e.to_errno(),
    }
}

pub fn mkdir(path: *const c_char, mode: libc::mode_t) -> i32 {
    if path.is_null() {
        return -libc::EINVAL;
    }

    let file_path = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    let (dir, name) = match path::find_parent_and_name(file_path) {
        Some((dir, name)) => (dir, name),
        None => return -libc::EINVAL,
    };

    match dir.new_child(
        name,
        InodeFileType::Directory,
        InodeMode::from(mode),
        || None,
    ) {
        Ok(_) => 0,
        Err(e) => e.to_errno(),
    }
}

pub fn rmdir(path: *const c_char) -> c_int {
    if path.is_null() {
        return -libc::EINVAL;
    }

    let file_path = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    if file_path == "/" {
        warn!("Cannot remove root directory");
        return -libc::EBUSY;
    }

    let Some((dir, name)) = path::find_parent_and_name(file_path) else {
        warn!("Invalid path: {}", file_path);
        return -libc::EINVAL;
    };

    match dir.rmdir(name.trim_end_matches('/')) {
        Ok(_) => 0,
        Err(e) => e.to_errno(),
    }
}

pub fn getdents(fd: i32, buf: *mut u8, buf_len: usize) -> c_int {
    let file_ops = {
        current_fd!(fd_manager, err: -libc::EBADF);
        match fd_manager.get_file_ops(fd) {
            Some(ops) => ops,
            None => return -libc::EBADF,
        }
    };

    let file = match file_ops.downcast_ref::<File>() {
        Some(file) => file,
        None => return -libc::EBADF,
    };
    if file.type_() != InodeFileType::Directory {
        return -libc::ENOTDIR;
    }

    let buf = unsafe { slice::from_raw_parts_mut(buf, buf_len) };
    let mut reader = DirBufferReader::new(buf);

    match file.getdents(&mut reader) {
        Ok(_) => reader.recv_len() as c_int,
        Err(e) => e.to_errno(),
    }
}

const AT_FDCWD: c_int = -100;

/// The directory a `*at` syscall resolves a relative path against.
pub(crate) fn resolve_dirfd(dirfd: c_int) -> Result<Arc<Dcache>, c_int> {
    if dirfd == AT_FDCWD {
        return Ok(path::get_working_dir());
    }
    let dcache = fd_to_dcache(dirfd).ok_or(-libc::EBADF)?;
    if dcache.type_() != InodeFileType::Directory {
        return Err(-libc::ENOTDIR);
    }
    Ok(dcache)
}

const X_OK: c_int = 1;
const W_OK: c_int = 2;
const R_OK: c_int = 4;

fn inode_permits(inode_mode: InodeMode, access: c_int) -> bool {
    (access & R_OK == 0 || inode_mode.is_readable())
        && (access & W_OK == 0 || inode_mode.is_writable())
        && (access & X_OK == 0 || inode_mode.is_executable())
}

pub fn faccessat(dirfd: c_int, path: *const c_char, mode: c_int, _flags: c_int) -> c_int {
    // TODO: reject unsupported `flags` (`AT_SYMLINK_NOFOLLOW`, `AT_EACCESS`,
    // `AT_EMPTY_PATH`).
    if path.is_null() || mode & !(R_OK | W_OK | X_OK) != 0 {
        return -libc::EINVAL;
    }

    let path_str = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    let dir = match resolve_dirfd(dirfd) {
        Ok(dir) => dir,
        Err(errno) => return errno,
    };

    match path::lookup_path(Some(&dir), path_str) {
        Some(dcache) if inode_permits(dcache.mode(), mode) => 0,
        Some(_) => -libc::EACCES,
        None => -libc::ENOENT,
    }
}

/// `O_NOCTTY`: opening a terminal never makes it the controlling terminal
/// here, so the bit is accepted and ignored. The vendored libc only exports
/// it for Linux targets while this layer is built for every board, hence the
/// numeric value.
const O_NOCTTY: c_int = 0o400;

/// Bits [`openat`] accepts: everything [`OpenFlags`] knows about, the access
/// mode and [`O_NOCTTY`]. Any other bit (O_PATH, O_TMPFILE, O_DIRECT,
/// O_ASYNC, O_NOATIME, O_DSYNC, ...) is rejected instead of being silently
/// dropped by `OpenFlags::from_bits_truncate`.
fn openat_flags_supported(flags: c_int) -> bool {
    let allowed = OpenFlags::all().bits() | libc::O_ACCMODE | O_NOCTTY;
    flags & !allowed == 0
}

/// Open `path` relative to `dirfd` (`AT_FDCWD` for the cwd) and return a new
/// file descriptor.
///
/// `mode` only matters when `flags` carries `O_CREAT`. An absolute `path`
/// ignores `dirfd`, as on Linux.
pub fn openat(dirfd: c_int, path: *const c_char, flags: c_int, mode: libc::mode_t) -> c_int {
    if path.is_null() {
        return -libc::EFAULT;
    }

    let path_str = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    if path_str.is_empty() {
        return -libc::ENOENT;
    }

    // A reserved access mode would reach `AccessMode::from`, which panics on
    // it, so it has to be rejected here.
    if flags & libc::O_ACCMODE == libc::O_ACCMODE || !openat_flags_supported(flags) {
        return -libc::EINVAL;
    }

    let dir = if path_str.starts_with('/') {
        None
    } else {
        match resolve_dirfd(dirfd) {
            Ok(dir) => Some(dir),
            Err(errno) => return errno,
        }
    };

    debug!(
        "[openat] dirfd = {}, path = {}, flags = {}, mode = {:o}",
        dirfd,
        path_str,
        flags_to_string(flags),
        mode
    );

    let file = {
        match path::open_path_at(dir.as_ref(), path_str, flags, mode) {
            Ok(file) => Arc::new(file),
            Err(e) => return e.to_errno(),
        }
    };

    current_fd!(mut fd_manager, err: -libc::EBADF);
    let fd = fd_manager.alloc_fd(file);
    fd as i32
}

#[repr(C)]
pub struct Timespec {
    pub tv_sec: libc::time_t,
    pub tv_nsec: libc::c_long,
}

crate::static_assert!(size_of::<Timespec>() == size_of::<libc::timespec>());

impl From<Duration> for Timespec {
    fn from(duration: Duration) -> Timespec {
        let sec = duration.as_secs() as libc::time_t;
        let nsec = duration.subsec_nanos() as libc::c_long;
        debug_assert!(sec >= 0); // nsec >= 0 always holds
        Timespec {
            tv_sec: sec,
            tv_nsec: nsec,
        }
    }
}

impl From<Timespec> for Duration {
    fn from(timespec: Timespec) -> Self {
        Duration::new(timespec.tv_sec as u64, timespec.tv_nsec as u32)
    }
}

#[repr(C)]
pub struct Stat {
    pub st_dev: libc::dev_t,
    pub st_ino: libc::ino_t,
    pub st_mode: libc::mode_t,
    pub st_nlink: libc::nlink_t,
    pub st_uid: libc::uid_t,
    pub st_gid: libc::gid_t,
    pub st_rdev: libc::dev_t,
    pub st_size: libc::off_t,
    __st_size_padding: libc::c_int,
    pub st_atim: Timespec,
    pub st_mtim: Timespec,
    pub st_ctim: Timespec,
    pub st_blksize: libc::blksize_t,
    pub st_blocks: libc::blkcnt_t,
    __st_spare: [libc::c_int; 2usize],
}

impl From<FileAttr> for Stat {
    fn from(attr: FileAttr) -> Self {
        Self {
            st_dev: attr.dev as libc::dev_t,
            st_ino: attr.ino as libc::ino_t,
            st_nlink: attr.nlinks as libc::nlink_t,
            st_mode: attr.mode as libc::mode_t,
            st_uid: attr.uid as libc::uid_t,
            st_gid: attr.gid as libc::gid_t,
            st_rdev: attr.rdev as libc::dev_t,
            st_size: attr.size as libc::off_t,
            __st_size_padding: 0,
            st_blksize: attr.blk_size as libc::blksize_t,
            st_blocks: (attr.blocks * (attr.blk_size / 512)) as libc::blkcnt_t,
            st_atim: attr.atime.into(),
            st_mtim: attr.mtime.into(),
            st_ctim: attr.ctime.into(),
            __st_spare: [0; 2],
        }
    }
}
crate::static_assert!(size_of::<Stat>() == size_of::<libc::stat>());

pub fn stat(path: *const c_char, buf: *mut Stat) -> c_int {
    if path.is_null() || buf.is_null() {
        return -libc::EINVAL;
    }

    let path_str = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    let dir_entry = match path::lookup_path(None, path_str) {
        Some(entry) => entry,
        None => return -libc::EINVAL,
    };
    let file_attr = dir_entry.inode().file_attr();

    let stat = Stat::from(file_attr);
    unsafe {
        copy_nonoverlapping(&stat, buf, 1);
    }
    0
}

pub fn fstat(fd: i32, buf: *mut Stat) -> c_int {
    debug!("fstat: fd = {}", fd);

    let file_ops = {
        current_fd!(fd_manager, err: -libc::EBADF);
        match fd_manager.get_file_ops(fd) {
            Some(ops) => ops,
            None => return -libc::EBADF,
        }
    };

    let file_attr = file_ops.stat();
    let stat = Stat::from(file_attr);
    if buf.is_null() {
        return -1;
    }
    unsafe {
        copy_nonoverlapping(&stat, buf, 1);
    }
    0
}

#[repr(C)]
pub struct Statfs {
    pub f_type: libc::c_ulong,
    pub f_bsize: libc::c_ulong,
    pub f_blocks: libc::fsblkcnt_t,
    pub f_bfree: libc::fsblkcnt_t,
    pub f_bavail: libc::fsblkcnt_t,
    pub f_files: libc::fsfilcnt_t,
    pub f_ffree: libc::fsfilcnt_t,
    pub f_fsid: u64,
    pub f_namelen: libc::c_ulong,
    pub f_frsize: libc::c_ulong,
    pub f_flags: libc::c_ulong,
    pub f_spare: [libc::c_ulong; 4],
}

impl From<FileSystemInfo> for Statfs {
    fn from(info: FileSystemInfo) -> Self {
        Self {
            f_type: info.magic as libc::c_ulong,
            f_bsize: info.bsize as libc::c_ulong,
            f_frsize: info.frsize as libc::c_ulong,
            f_blocks: info.blocks as libc::fsblkcnt_t,
            f_bfree: info.bfree as libc::fsblkcnt_t,
            f_bavail: info.bavail as libc::fsblkcnt_t,
            f_files: info.files as libc::fsfilcnt_t,
            f_ffree: info.ffree as libc::fsfilcnt_t,
            f_fsid: info.fsid,
            f_namelen: info.namelen as libc::c_ulong,
            f_flags: info.flags as libc::c_ulong,
            f_spare: [0; 4],
        }
    }
}
crate::static_assert!(size_of::<Statfs>() == size_of::<libc::statfs>());

pub fn statfs(path: *const c_char, buf: *mut Statfs) -> c_int {
    if path.is_null() || buf.is_null() {
        return -libc::EINVAL;
    }

    let path_str = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    let dir_entry = match path::lookup_path(None, path_str) {
        Some(entry) => entry,
        None => return -libc::EINVAL,
    };
    let fs_info = if let Some(fs) = dir_entry.fs() {
        fs.fs_info()
    } else {
        return -libc::EAGAIN;
    };

    let statvfs = Statfs::from(fs_info);
    unsafe {
        copy_nonoverlapping(&statvfs, buf, 1);
    }
    0
}

pub fn fstatfs(fd: i32, buf: *mut Statfs) -> c_int {
    debug!("fstat: fd = {}", fd);

    let Some(dcache) = fd_to_dcache(fd) else {
        return -libc::EBADF;
    };

    let statvfs = Statfs::from(dcache.fs_info());
    unsafe {
        copy_nonoverlapping(&statvfs, buf, 1);
    }
    0
}

pub fn chdir(path: *const c_char) -> c_int {
    if path.is_null() {
        return -libc::EINVAL;
    }

    let path_str = match unsafe { CStr::from_ptr(path).to_str() } {
        Ok(s) => s,
        Err(_) => return -libc::EINVAL,
    };

    let dir_entry = match path::lookup_path(None, path_str) {
        Some(entry) => entry,
        None => return -libc::EINVAL,
    };

    match path::set_working_dir(dir_entry.clone()) {
        Ok(_) => 0,
        Err(e) => e.to_errno(),
    }
}

pub fn getcwd(buf: *mut c_char, len: usize) -> c_int {
    if buf.is_null() || len == 0 {
        return -libc::EINVAL;
    }

    let cwd_str = path::get_working_dir_path();
    let cwd_str_len = cwd_str.len();
    if cwd_str_len > len - 1 {
        return -libc::ERANGE;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(cwd_str.as_ptr(), buf as *mut u8, cwd_str_len);
        *(buf as *mut u8).add(cwd_str_len) = 0;
    }
    cwd_str_len as c_int
}

/// Convert open flags to readable string for debugging
fn flags_to_string(flags: c_int) -> String {
    let mut result = String::new();

    // Check access mode
    match flags & libc::O_ACCMODE {
        x if x == libc::O_RDONLY => result.push_str("O_RDONLY"),
        x if x == libc::O_WRONLY => result.push_str("O_WRONLY"),
        x if x == libc::O_RDWR => result.push_str("O_RDWR"),
        _ => result.push_str("O_UNKNOWN"),
    }

    // Check creation flags
    if flags & libc::O_CREAT != 0 {
        result.push_str("| O_CREAT");
    }
    if flags & libc::O_EXCL != 0 {
        result.push_str("| O_EXCL");
    }
    if flags & libc::O_TRUNC != 0 {
        result.push_str("| O_TRUNC");
    }
    if flags & libc::O_APPEND != 0 {
        result.push_str("| O_APPEND");
    }
    if flags & libc::O_NONBLOCK != 0 {
        result.push_str("| O_NONBLOCK");
    }
    if flags & libc::O_SYNC != 0 {
        result.push_str("| O_SYNC");
    }
    // Add directory-related flags
    if flags & libc::O_DIRECTORY != 0 {
        result.push_str("| O_DIRECTORY");
    }
    if flags & libc::O_NOFOLLOW != 0 {
        result.push_str("| O_NOFOLLOW");
    }
    if flags & libc::O_CLOEXEC != 0 {
        result.push_str("| O_CLOEXEC");
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vfs::dirent::{Dirent, DirentType};
    use blueos_test_macro::test;
    use libc;

    // Mock data for testing
    const TEST_PATH: *const c_char = c"/test/file.txt".as_ptr() as *const c_char;
    const TEST_DIR: *const c_char = c"/test".as_ptr() as *const c_char;
    const TEST_SUB_DIR: *const c_char = c"/test/subdir".as_ptr() as *const c_char;
    const ROOT_DIR: *const c_char = c"/".as_ptr() as *const c_char;

    #[test]
    fn test_open_invalid_path() {
        // Test with null pointer
        let result = open(core::ptr::null(), libc::O_RDONLY, 0o644);
        assert_eq!(result, code::EINVAL.to_errno());
    }

    #[test]
    fn test_open_create_file() {
        let result = mkdir(TEST_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        let fd = open(TEST_PATH, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(fd > 0);

        let result = close(fd);
        assert_eq!(result, code::EOK.to_errno());

        let fd = open(TEST_PATH, libc::O_WRONLY, 0o644);
        assert!(fd > 0);

        let result = close(fd);
        assert_eq!(result, code::EOK.to_errno());

        let result = unlink(TEST_PATH);
        assert_eq!(result, code::EOK.to_errno());

        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());
    }

    #[test]
    fn test_openat_cwd_creates_file() {
        assert_eq!(mkdir(TEST_DIR, 0o755), code::EOK.to_errno());

        let path = c"/test/at.txt".as_ptr() as *const c_char;
        let fd = openat(AT_FDCWD, path, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(fd > 0);
        assert_eq!(close(fd), code::EOK.to_errno());

        // The file is reachable through the plain absolute path as well.
        let fd = openat(AT_FDCWD, path, libc::O_RDONLY, 0);
        assert!(fd > 0);
        assert_eq!(close(fd), code::EOK.to_errno());

        assert_eq!(unlink(path), code::EOK.to_errno());
        assert_eq!(rmdir(TEST_DIR), code::EOK.to_errno());
    }

    #[test]
    fn test_openat_relative_to_dirfd() {
        assert_eq!(mkdir(TEST_DIR, 0o755), code::EOK.to_errno());
        let dirfd = openat(AT_FDCWD, TEST_DIR, libc::O_RDONLY | libc::O_DIRECTORY, 0);
        assert!(dirfd > 0);

        let name = c"at-rel.txt".as_ptr() as *const c_char;
        let fd = openat(dirfd, name, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(fd > 0);
        let data = b"openat";
        assert_eq!(write(fd, data.as_ptr(), data.len()), data.len() as isize);
        assert_eq!(close(fd), code::EOK.to_errno());

        // The file was created under /test, not under the cwd.
        let full = c"/test/at-rel.txt".as_ptr() as *const c_char;
        let fd = openat(AT_FDCWD, full, libc::O_RDONLY, 0);
        assert!(fd > 0);
        let mut buf = [0u8; 16];
        let n = read(fd, buf.as_mut_ptr(), buf.len());
        assert_eq!(n, data.len() as isize);
        assert_eq!(&buf[..data.len()], data);
        assert_eq!(close(fd), code::EOK.to_errno());

        // The same name relative to the directory fd resolves there too.
        let fd = openat(dirfd, name, libc::O_RDONLY, 0);
        assert!(fd > 0);
        let n = read(fd, buf.as_mut_ptr(), buf.len());
        assert_eq!(n, data.len() as isize);
        assert_eq!(&buf[..data.len()], data);
        assert_eq!(close(fd), code::EOK.to_errno());

        assert_eq!(unlink(full), code::EOK.to_errno());
        assert_eq!(close(dirfd), code::EOK.to_errno());
        assert_eq!(rmdir(TEST_DIR), code::EOK.to_errno());
    }

    #[test]
    fn test_openat_absolute_path_ignores_dirfd() {
        assert_eq!(mkdir(TEST_DIR, 0o755), code::EOK.to_errno());

        let path = c"/test/at-abs.txt".as_ptr() as *const c_char;
        // An unusable dirfd is never looked at for an absolute path.
        let fd = openat(-1, path, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(fd > 0);
        assert_eq!(close(fd), code::EOK.to_errno());

        assert_eq!(unlink(path), code::EOK.to_errno());
        assert_eq!(rmdir(TEST_DIR), code::EOK.to_errno());
    }

    #[test]
    fn test_openat_dirfd_errors() {
        assert_eq!(mkdir(TEST_DIR, 0o755), code::EOK.to_errno());
        let file = openat(AT_FDCWD, TEST_PATH, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(file > 0);
        let rel = c"rel".as_ptr() as *const c_char;

        // Relative path against a descriptor that is not open.
        assert_eq!(openat(-1, rel, libc::O_RDONLY, 0), -libc::EBADF);
        // Relative path against a descriptor that is not a directory.
        assert_eq!(openat(file, rel, libc::O_RDONLY, 0), -libc::ENOTDIR);
        // The same descriptor is ignored for an absolute path.
        let fd = openat(file, TEST_PATH, libc::O_RDONLY, 0);
        assert!(fd > 0);
        assert_eq!(close(fd), code::EOK.to_errno());

        assert_eq!(close(file), code::EOK.to_errno());
        assert_eq!(unlink(TEST_PATH), code::EOK.to_errno());
        assert_eq!(rmdir(TEST_DIR), code::EOK.to_errno());
    }

    #[test]
    fn test_openat_invalid_params() {
        let rel = c"rel".as_ptr() as *const c_char;

        assert_eq!(
            openat(AT_FDCWD, core::ptr::null(), libc::O_RDONLY, 0),
            -libc::EFAULT
        );
        assert_eq!(
            openat(AT_FDCWD, c"".as_ptr() as *const c_char, libc::O_RDONLY, 0),
            -libc::ENOENT
        );
        // The reserved access mode would panic deeper down.
        assert_eq!(openat(AT_FDCWD, rel, libc::O_ACCMODE, 0), -libc::EINVAL);
        // A flag bit nothing knows about is rejected, not silently dropped.
        // (0o10000000 is O_DIRECTORY here, so pick a bit no flag claims.)
        assert_eq!(
            openat(AT_FDCWD, rel, libc::O_RDONLY | 0o20000000, 0),
            -libc::EINVAL
        );
    }

    #[test]
    fn test_close_invalid_fd() {
        // Test closing invalid file descriptor
        let result = close(-1);
        assert_eq!(result, code::EBADF.to_errno());

        let result = close(1000);
        assert_eq!(result, code::EBADF.to_errno());
    }

    #[test]
    fn test_close_releases_fd_once() {
        assert_eq!(mkdir(TEST_DIR, 0o755), code::EOK.to_errno());

        // A regular file: the descriptor is gone after the first close, and a
        // second close on the same number must fail instead of double-closing.
        let fd = open(TEST_PATH, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(fd > 0);
        assert_eq!(close(fd), code::EOK.to_errno());
        assert_eq!(close(fd), code::EBADF.to_errno());

        // A directory descriptor is closed the same way.
        let dirfd = open(TEST_DIR, libc::O_RDONLY | libc::O_DIRECTORY, 0);
        assert!(dirfd > 0);
        assert_eq!(close(dirfd), code::EOK.to_errno());
        assert_eq!(close(dirfd), code::EBADF.to_errno());

        assert_eq!(unlink(TEST_PATH), code::EOK.to_errno());
        assert_eq!(rmdir(TEST_DIR), code::EOK.to_errno());
    }

    #[test]
    fn test_read_invalid_params() {
        // Test with null buffer
        let result = read(0, core::ptr::null_mut(), 100);
        assert_eq!(result, code::EINVAL.to_errno() as isize);

        // Test with invalid fd
        let mut buffer = [0u8; 100];
        let result = read(-1, buffer.as_mut_ptr(), 100);
        assert_eq!(result, code::EBADF.to_errno() as isize);
    }

    #[test]
    fn test_write_invalid_fd() {
        let result = write(-1, b"test".as_ptr(), 4);
        assert_eq!(result, code::EBADF.to_errno() as isize);
    }

    #[test]
    fn test_lseek_invalid_params() {
        // Test with invalid file descriptor
        let result = lseek(-1, 0, libc::SEEK_SET);
        assert_eq!(result, code::EBADF.to_errno() as i64);

        // Test with invalid whence
        let result = lseek(0, 0, 999);
        assert_eq!(result, code::EINVAL.to_errno() as i64);

        // Test with negative offset for SEEK_SET
        let result = lseek(0, -1, libc::SEEK_SET);
        assert_eq!(result, code::EINVAL.to_errno() as i64);
    }

    #[test]
    fn test_mkdir_invalid_path() {
        // Test with empty path
        let result = mkdir(core::ptr::null(), 0o755);
        assert_eq!(result, code::EINVAL.to_errno());

        // Test with root path
        let result = mkdir(ROOT_DIR, 0o755);
        assert_eq!(result, code::EEXIST.to_errno());
    }

    #[test]
    fn test_rmdir_invalid_path() {
        // Test with empty path
        let result = rmdir(core::ptr::null());
        assert_eq!(result, code::EINVAL.to_errno());

        // Test with non-existent path
        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::ENOENT.to_errno());
    }

    #[test]
    fn test_rename_invalid_path() {
        assert_eq!(
            rename(core::ptr::null(), TEST_PATH),
            code::EINVAL.to_errno()
        );
        assert_eq!(
            rename(TEST_PATH, core::ptr::null()),
            code::EINVAL.to_errno()
        );
    }

    #[test]
    fn test_rename_missing_source() {
        let new_path = c"/test/new.txt".as_ptr() as *const c_char;
        assert_eq!(rename(TEST_PATH, new_path), code::ENOENT.to_errno());
    }

    #[test]
    fn test_rename_existing_target() {
        let old_path = c"/rename-old".as_ptr() as *const c_char;
        let new_path = c"/rename-new".as_ptr() as *const c_char;
        let old_fd = open(old_path, libc::O_CREAT | libc::O_WRONLY, 0o644);
        let new_fd = open(new_path, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(old_fd > 0);
        assert!(new_fd > 0);
        assert_eq!(close(old_fd), code::EOK.to_errno());
        assert_eq!(close(new_fd), code::EOK.to_errno());
        assert_eq!(rename(old_path, new_path), code::EEXIST.to_errno());
        assert_eq!(unlink(old_path), code::EOK.to_errno());
        assert_eq!(unlink(new_path), code::EOK.to_errno());
    }

    #[test]
    fn test_rename_rejects_descendant_target() {
        let source = c"/rename-dir".as_ptr() as *const c_char;
        let child = c"/rename-dir/child".as_ptr() as *const c_char;
        let target = c"/rename-dir/child/moved".as_ptr() as *const c_char;
        assert_eq!(mkdir(source, 0o755), code::EOK.to_errno());
        assert_eq!(mkdir(child, 0o755), code::EOK.to_errno());
        assert_eq!(rename(source, target), code::EINVAL.to_errno());
        assert_eq!(rmdir(child), code::EOK.to_errno());
        assert_eq!(rmdir(source), code::EOK.to_errno());
    }

    #[test]
    fn test_dir() {
        let result = open(TEST_DIR, libc::O_RDONLY, 0o755);
        assert_eq!(result, code::ENOENT.to_errno());

        let result = mkdir(TEST_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());
    }

    #[test]
    fn test_sub_dir() {
        let result = open(TEST_DIR, libc::O_RDONLY, 0o755);
        assert_eq!(result, code::ENOENT.to_errno());

        let result = mkdir(TEST_SUB_DIR, 0o755);
        assert_eq!(result, code::EINVAL.to_errno());

        let result = mkdir(TEST_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        let result = mkdir(TEST_SUB_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        let dir = open(TEST_SUB_DIR, libc::O_RDONLY, 0o755);
        assert!(dir > 0);

        let mut buf = [0u8; 256];
        let len = getdents(dir, buf.as_mut_ptr(), buf.len());
        assert!(len > 0);

        let result = close(dir);
        assert_eq!(result, code::EOK.to_errno());

        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::ENOTEMPTY.to_errno());

        let result = rmdir(TEST_SUB_DIR);
        assert_eq!(result, code::EOK.to_errno());

        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());
    }

    #[test]
    fn test_fcntl_invalid_params() {
        // Test F_GETFD with invalid fd
        let result = fcntl(-1, libc::F_GETFD, 0);
        assert_eq!(result, code::EBADF.to_errno());

        // Test F_SETFD with invalid fd
        let result = fcntl(-1, libc::F_SETFD, 0);
        assert_eq!(result, code::EBADF.to_errno());

        // Test F_SETFD with invalid flags
        let result = fcntl(0, libc::F_SETFD, 256); // flags > u8::MAX
        assert_eq!(result, code::ENOSYS.to_errno());

        // Test unsupported command
        let result = fcntl(0, 999, 0);
        assert_eq!(result, code::ENOSYS.to_errno());
    }

    #[test]
    fn test_dup_and_dup2() {
        assert_eq!(mkdir(TEST_DIR, 0o755), code::EOK.to_errno());
        let path = c"/test/dup.txt".as_ptr() as *const c_char;
        let fd = open(path, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(fd >= 0);
        assert_eq!(write(fd, b"dup".as_ptr(), 3), 3);
        assert_eq!(close(fd), code::EOK.to_errno());

        let fd = open(path, libc::O_RDONLY, 0);
        assert!(fd >= 0);
        let duplicated = dup(fd);
        assert!(duplicated >= 0);
        assert_ne!(duplicated, fd);

        let mut first = [0u8; 1];
        assert_eq!(read(duplicated, first.as_mut_ptr(), 1), 1);
        assert_eq!(&first, b"d");
        assert_eq!(close(duplicated), code::EOK.to_errno());

        let target = open(path, libc::O_RDONLY, 0);
        assert!(target >= 0);
        assert_eq!(dup2(fd, target), target);
        let mut replaced = [0u8; 3];
        assert_eq!(read(target, replaced.as_mut_ptr(), 3), 3);
        assert_eq!(&replaced, b"dup");
        assert_eq!(dup2(fd, fd), fd);
        assert_eq!(dup2(-1, fd), code::EBADF.to_errno());
        assert_eq!(dup2(fd, -1), code::EBADF.to_errno());

        assert_eq!(dup3(fd, target, 0), target);
        assert_eq!(dup3(fd, fd, 0), code::EINVAL.to_errno());
        assert_eq!(dup3(fd, target, 1), code::EINVAL.to_errno());
        assert_eq!(fcntl(target, libc::F_GETFD, 0), 0);
        assert_eq!(close(target), code::EOK.to_errno());
        assert_eq!(close(fd), code::EOK.to_errno());
        assert_eq!(unlink(path), code::EOK.to_errno());
        assert_eq!(rmdir(TEST_DIR), code::EOK.to_errno());
    }

    #[test]
    fn test_dup_cloexec() {
        assert_eq!(mkdir(TEST_DIR, 0o755), code::EOK.to_errno());
        let path = c"/test/dup-cloexec.txt".as_ptr() as *const c_char;
        let fd = open(path, libc::O_CREAT | libc::O_RDONLY, 0o644);
        assert!(fd >= 0);
        let duplicated = dup3(fd, 20, libc::O_CLOEXEC);
        assert_eq!(duplicated, 20);
        assert_eq!(fcntl(duplicated, libc::F_GETFD, 0), 1);
        assert_eq!(dup(fd), fd + 1);
        assert_eq!(fcntl(fd + 1, libc::F_GETFD, 0), 0);
        assert_eq!(close(fd + 1), code::EOK.to_errno());
        assert_eq!(close(duplicated), code::EOK.to_errno());
        assert_eq!(close(fd), code::EOK.to_errno());
        assert_eq!(unlink(path), code::EOK.to_errno());
        assert_eq!(rmdir(TEST_DIR), code::EOK.to_errno());
    }

    #[test]
    fn test_fcntl_dupfd() {
        // Test F_DUPFD with invalid source fd
        let result = fcntl(-1, libc::F_DUPFD, 0);
        assert_eq!(result, code::EBADF.to_errno());

        // Test F_DUPFD_CLOEXEC with invalid source fd
        let result = fcntl(-1, libc::F_DUPFD_CLOEXEC, 0);
        assert_eq!(result, code::EBADF.to_errno());
    }

    #[test]
    fn test_mount_invalid_params() {
        // Test with invalid target path
        let result = mount(
            core::ptr::null(),
            core::ptr::null(),
            core::ptr::null(),
            0,
            core::ptr::null(),
        );
        assert_eq!(result, code::EINVAL.to_errno());
    }

    #[test]
    fn test_getdents_current_dir() {
        let dir = open(c".".as_ptr() as *const c_char, libc::O_RDONLY, 0o755);
        assert!(dir > 0);

        let mut buf = [0u8; 512];
        // Print return value of each readdir call
        let len = getdents(dir, buf.as_mut_ptr(), buf.len());
        assert!(len > 0);
        let mut next_entry = 0;
        while next_entry < len as usize {
            let entry = unsafe { Dirent::from_buf_ref(&buf[next_entry..]) };
            if entry.type_() == DirentType::Dir {
                #[cfg(not(use_defmt))]
                println!(
                    "[VFS Test DirectoryTree]: Found directory: {} {} {}",
                    entry.ino(),
                    entry.off(),
                    entry.name().unwrap().to_string_lossy()
                );
                #[cfg(use_defmt)]
                println!(
                    "[VFS Test DirectoryTree]: Found directory: {} {} {}",
                    entry.ino(),
                    entry.off(),
                    defmt::Display2Format(&entry.name().unwrap().to_string_lossy())
                );
            } else {
                #[cfg(not(use_defmt))]
                println!(
                    "[VFS Test DirectoryTree]: Found file: {} {} {}",
                    entry.ino(),
                    entry.off(),
                    entry.name().unwrap().to_string_lossy()
                );
                #[cfg(use_defmt)]
                println!(
                    "[VFS Test DirectoryTree]: Found file: {} {} {}",
                    entry.ino(),
                    entry.off(),
                    defmt::Display2Format(&entry.name().unwrap().to_string_lossy())
                );
            }
            next_entry += entry.reclen() as usize;
        }

        // Close directory
        close(dir);
    }

    #[test]
    fn test_getdents_parent_dir() {
        let dir = open(c"..".as_ptr() as *const c_char, libc::O_RDONLY, 0o755);
        assert!(dir > 0);

        let mut buf = [0u8; 512];
        // Print return value of each readdir call
        let len = getdents(dir, buf.as_mut_ptr(), buf.len());
        assert!(len > 0);
        let mut next_entry = 0;
        while next_entry < len as usize {
            let entry = unsafe { Dirent::from_buf_ref(&buf[next_entry..]) };
            if entry.type_() == DirentType::Dir {
                #[cfg(not(use_defmt))]
                println!(
                    "[VFS Test DirectoryTree]: Found directory: {} {} {}",
                    entry.ino(),
                    entry.off(),
                    entry.name().unwrap().to_string_lossy()
                );
                #[cfg(use_defmt)]
                println!(
                    "[VFS Test DirectoryTree]: Found directory: {} {} {}",
                    entry.ino(),
                    entry.off(),
                    defmt::Display2Format(&entry.name().unwrap().to_string_lossy())
                );
            } else {
                #[cfg(not(use_defmt))]
                println!(
                    "[VFS Test DirectoryTree]: Found file: {} {} {}",
                    entry.ino(),
                    entry.off(),
                    entry.name().unwrap().to_string_lossy()
                );
                #[cfg(use_defmt)]
                println!(
                    "[VFS Test DirectoryTree]: Found file: {} {} {}",
                    entry.ino(),
                    entry.off(),
                    defmt::Display2Format(&entry.name().unwrap().to_string_lossy())
                );
            }
            next_entry += entry.reclen() as usize;
        }

        // Close directory
        close(dir);
    }

    #[test]
    fn test_chdir() {
        let result = mkdir(TEST_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        let result = chdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());
        let mut buf = [0u8; 256];
        let result = getcwd(buf.as_mut_ptr() as *mut c_char, buf.len());
        assert!(result > 0);
        unsafe {
            let path = CStr::from_ptr(buf.as_ptr() as *const c_char);
            assert_eq!(path, CStr::from_ptr(TEST_DIR));
        }

        let result = chdir(TEST_SUB_DIR);
        assert_eq!(result, code::EINVAL.to_errno());

        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());

        let result = chdir(ROOT_DIR);
        assert_eq!(result, code::EOK.to_errno());
    }

    /// Per-process cwd/root anchors (mechanism only — syscall glue is
    /// exercised by `test_chdir`, which now flows through the owning
    /// process's anchors via `path::get/set_working_dir`).
    #[cfg(enable_process)]
    #[test]
    fn test_per_process_fs_isolation() {
        use crate::process::{current_process, ProcessManager};

        let mgr = ProcessManager::get();
        let owner = current_process().expect("test thread must own a process");

        // Snapshot the owner's anchors so parallel mutation by other tests
        // doesn't race with the isolation asserts below.
        let owner_cwd = owner.cwd();
        let owner_root = owner.root();

        // A fresh process anchors both cwd and root where its parent's are.
        let child = mgr
            .create_process(alloc::sync::Arc::downgrade(&owner))
            .expect("create_process failed");
        let child_pid = child.pid();
        assert!(Arc::ptr_eq(&child.cwd(), &owner_cwd));
        assert!(Arc::ptr_eq(&child.root(), &owner_root));

        // Updating the child's anchors leaves the owning process untouched.
        let dev = path::lookup_path(None, "/dev").expect("/dev must be mounted");
        child.set_cwd(dev.clone());
        child.set_root(dev.clone());
        assert!(Arc::ptr_eq(&child.cwd(), &dev));
        assert!(Arc::ptr_eq(&child.root(), &dev));
        assert!(Arc::ptr_eq(&owner.cwd(), &owner_cwd));
        assert!(Arc::ptr_eq(&owner.root(), &owner_root));

        mgr.destroy_process(child_pid);
    }

    /// Syscall-level behavior of the per-process anchors: chdir/getcwd flow
    /// through the owning process's cwd, absolute-path resolution is bounded
    /// at the process root (`..` cannot escape it), and getcwd reports paths
    /// relative to the process root.
    #[cfg(enable_process)]
    #[test]
    fn test_chdir_getcwd_with_process_root() {
        use crate::process::current_process;

        let owner = current_process().expect("test thread must own a process");
        let saved_cwd = owner.cwd();
        let saved_root = owner.root();

        let dev = path::lookup_path(None, "/dev").expect("/dev must be mounted");

        // chdir/getcwd round trip through the owning process's anchors.
        assert_eq!(chdir(c"/dev".as_ptr() as *const c_char), 0);
        let mut buf = [0u8; 256];
        let len = getcwd(buf.as_mut_ptr() as *mut c_char, buf.len());
        assert_eq!(len, 4);
        assert_eq!(&buf[..4], b"/dev");

        // With the process root at /dev, ".." stays at the root and getcwd
        // reports the cwd relative to it ("/" since cwd == root).
        owner.set_root(dev.clone());
        let up = path::lookup_path(None, "/..").expect("/.. must resolve");
        assert!(Arc::ptr_eq(&up, &dev));
        let len = getcwd(buf.as_mut_ptr() as *mut c_char, buf.len());
        assert_eq!(len, 1);
        assert_eq!(&buf[..1], b"/");

        // Restore, then verify the owner's original anchors are back.
        owner.set_cwd(saved_cwd.clone());
        owner.set_root(saved_root.clone());
        assert!(Arc::ptr_eq(&owner.cwd(), &saved_cwd));
        assert!(Arc::ptr_eq(&owner.root(), &saved_root));
    }

    #[test]
    fn test_truncate_invalid_params() {
        // Test with null path
        let result = truncate(core::ptr::null(), 100);
        assert_eq!(result, code::EINVAL.to_errno());

        // Test with non-existent path
        let result = truncate(TEST_PATH, 100);
        assert_eq!(result, code::EINVAL.to_errno());
    }

    #[test]
    fn test_truncate_file() {
        // Create directory and file
        let result = mkdir(TEST_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        let fd = open(TEST_PATH, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(fd > 0);

        // Write some data to file
        let test_data = b"Hello, World!";
        let write_result = write(fd, test_data.as_ptr(), test_data.len());
        assert_eq!(write_result, test_data.len() as isize);

        // Close file
        let result = close(fd);
        assert_eq!(result, code::EOK.to_errno());

        // Test truncate to smaller size
        let result = truncate(TEST_PATH, 5);
        assert_eq!(result, code::EOK.to_errno());

        // Open file and read to verify truncation
        let fd = open(TEST_PATH, libc::O_RDONLY, 0o644);
        assert!(fd > 0);

        let mut buffer = [0u8; 20];
        let read_result = read(fd, buffer.as_mut_ptr(), buffer.len());
        assert_eq!(read_result, 5);

        // Verify content is truncated
        assert_eq!(&buffer[0..5], b"Hello");

        // Close file
        let result = close(fd);
        assert_eq!(result, code::EOK.to_errno());

        // Test truncate to larger size
        let result = truncate(TEST_PATH, 20);
        assert_eq!(result, code::EOK.to_errno());

        // Open file and read to verify expansion
        let fd = open(TEST_PATH, libc::O_RDONLY, 0o644);
        assert!(fd > 0);

        let mut buffer = [0u8; 25];
        let read_result = read(fd, buffer.as_mut_ptr(), buffer.len());
        assert_eq!(read_result, 20);

        // Verify original content is preserved, rest is zero-filled
        assert_eq!(&buffer[0..5], b"Hello");
        assert_eq!(&buffer[5..20], &[0u8; 15]);

        // Close file
        let result = close(fd);
        assert_eq!(result, code::EOK.to_errno());

        // Cleanup
        let result = unlink(TEST_PATH);
        assert_eq!(result, code::EOK.to_errno());

        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());
    }

    #[test]
    fn test_ftruncate_invalid_params() {
        // Test with invalid file descriptor
        let result = ftruncate(-1, 100);
        assert_eq!(result, code::EBADF.to_errno());

        let result = ftruncate(1000, 100);
        assert_eq!(result, code::EBADF.to_errno());
    }

    #[test]
    fn test_ftruncate_file() {
        // Create directory and file
        let result = mkdir(TEST_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        let fd = open(TEST_PATH, libc::O_CREAT | libc::O_RDWR, 0o644);
        assert!(fd > 0);

        // Write some data to file
        let test_data = b"Hello, World!";
        let write_result = write(fd, test_data.as_ptr(), test_data.len());
        assert_eq!(write_result, test_data.len() as isize);

        // Test ftruncate to smaller size
        let result = ftruncate(fd, 5);
        assert_eq!(result, code::EOK.to_errno());

        // Seek to beginning and read to verify truncation
        let seek_result = lseek(fd, 0, libc::SEEK_SET);
        assert_eq!(seek_result, 0);

        let mut buffer = [0u8; 20];
        let read_result = read(fd, buffer.as_mut_ptr(), buffer.len());
        assert_eq!(read_result, 5);

        // Verify content is truncated
        assert_eq!(&buffer[0..5], b"Hello");

        // Test ftruncate to larger size
        let result = ftruncate(fd, 20);
        assert_eq!(result, code::EOK.to_errno());

        // Seek to beginning and read to verify expansion
        let seek_result = lseek(fd, 0, libc::SEEK_SET);
        assert_eq!(seek_result, 0);

        let mut buffer = [0u8; 25];
        let read_result = read(fd, buffer.as_mut_ptr(), buffer.len());
        assert_eq!(read_result, 20);

        // Verify original content is preserved, rest is zero-filled
        assert_eq!(&buffer[0..5], b"Hello");
        assert_eq!(&buffer[5..20], &[0u8; 15]);

        // Close file
        let result = close(fd);
        assert_eq!(result, code::EOK.to_errno());

        // Cleanup
        let result = unlink(TEST_PATH);
        assert_eq!(result, code::EOK.to_errno());

        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());
    }

    #[test]
    fn test_truncate_directory() {
        // Create directory
        let result = mkdir(TEST_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        // Try to truncate directory (should fail)
        let result = truncate(TEST_DIR, 100);
        assert_eq!(result, code::EISDIR.to_errno());

        // Cleanup
        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());
    }

    #[test]
    fn test_ftruncate_readonly_file() {
        // Create directory and file
        let result = mkdir(TEST_DIR, 0o755);
        assert_eq!(result, code::EOK.to_errno());

        let fd = open(TEST_PATH, libc::O_CREAT | libc::O_WRONLY, 0o644);
        assert!(fd > 0);

        // Write some data
        let test_data = b"Hello, World!";
        let write_result = write(fd, test_data.as_ptr(), test_data.len());
        assert_eq!(write_result, test_data.len() as isize);

        // Close file
        let result = close(fd);
        assert_eq!(result, code::EOK.to_errno());

        // Open file as read-only
        let fd = open(TEST_PATH, libc::O_RDONLY, 0o644);
        assert!(fd > 0);

        // Try to truncate read-only file (should fail)
        let result = ftruncate(fd, 5);
        assert_eq!(result, code::EACCES.to_errno());

        // Close file
        let result = close(fd);
        assert_eq!(result, code::EOK.to_errno());

        // Cleanup
        let result = unlink(TEST_PATH);
        assert_eq!(result, code::EOK.to_errno());

        let result = rmdir(TEST_DIR);
        assert_eq!(result, code::EOK.to_errno());
    }
}
