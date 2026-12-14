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

//! Provides utility functions for path processing
#[cfg(enable_process)]
use crate::process::current_process;
use crate::{
    error::{code, Error},
    vfs::{
        dcache::{Dcache, SYMLINK_MAX},
        file::{AccessMode, File, OpenFlags},
        inode_mode::{mode_t, InodeFileType, InodeMode},
        root::get_root_dir,
    },
};
use alloc::{string::String, sync::Arc};
use spin::{Mutex as SpinMutex, Once};

// FIXME: move WORKING_DIR to FsEnv
static WORKING_DIR: Once<SpinMutex<Arc<Dcache>>> = Once::new();

/// The owning process's `(cwd, root)` filesystem anchors, if any.
#[cfg(enable_process)]
fn cur_process_fs() -> Option<(Arc<Dcache>, Arc<Dcache>)> {
    current_process().map(|p| (p.cwd(), p.root()))
}

/// Path-resolution root anchor: the owning process's chroot-equivalent
/// root if any, else the global vfs root.
#[cfg(enable_process)]
pub(crate) fn get_root_for_current() -> Arc<Dcache> {
    match cur_process_fs() {
        Some((_, root)) => root,
        None => get_root_dir().clone(),
    }
}

/// Without process support there are no per-process anchors, so path
/// resolution is always bounded at the global vfs root.
#[cfg(not(enable_process))]
pub(crate) fn get_root_for_current() -> Arc<Dcache> {
    get_root_dir().clone()
}

/// `(cwd, root)` anchors for a fresh process: both at the vfs root.
#[cfg(enable_process)]
pub fn default_process_fs() -> (Arc<Dcache>, Arc<Dcache>) {
    let root = get_root_dir().clone();
    (root.clone(), root)
}

/// The global fallback cwd, used when there is no owning process (boot-time
/// vfs init, idle threads) and as the only cwd without process support.
fn global_working_dir() -> Arc<Dcache> {
    WORKING_DIR
        .call_once(|| {
            let dir: &'static Arc<Dcache> = get_root_dir();
            SpinMutex::new(dir.clone())
        })
        .lock()
        .clone()
}

pub fn get_working_dir() -> Arc<Dcache> {
    #[cfg(enable_process)]
    if let Some((cwd, _)) = cur_process_fs() {
        return cwd;
    }
    global_working_dir()
}

pub fn get_working_dir_path() -> String {
    let cwd = get_working_dir();
    cwd.path_relative_to(&get_root_for_current())
        .unwrap_or_else(|| cwd.get_full_path())
}

pub fn set_working_dir(dir: Arc<Dcache>) -> Result<(), Error> {
    #[cfg(enable_process)]
    if let Some(process) = current_process() {
        process.set_cwd(dir);
        return Ok(());
    }
    // No process context: mutate the global anchor instead.
    let mut working_dir = WORKING_DIR
        .call_once(|| {
            let dir: &'static Arc<Dcache> = get_root_dir();
            SpinMutex::new(dir.clone())
        })
        .lock();
    *working_dir = dir;
    Ok(())
}

enum FilePath<'a> {
    Absolute(&'a str),
    Relative(&'a str),
}

impl<'a> FilePath<'a> {
    pub fn new(path: &'a str) -> Self {
        if path.starts_with('/') {
            FilePath::Absolute(path)
        } else {
            FilePath::Relative(path)
        }
    }
}

/// Maximum number of symbolic links followed during one path lookup.
const MAX_SYMLINK_DEPTH: usize = 8;

/// Resolve `path` to a dcache entry, following symbolic links.
///
/// A relative `path` is resolved against `dir` when given, else against the
/// owning process's cwd. An absolute `path` always starts at the process
/// root and ignores `dir`.
pub fn resolve_path(dir: Option<&Arc<Dcache>>, path: &str) -> Result<Arc<Dcache>, Error> {
    resolve_path_follow(dir, path, true)
}

/// [`resolve_path`] without the failure reason.
pub fn lookup_path(dir: Option<&Arc<Dcache>>, path: &str) -> Option<Arc<Dcache>> {
    resolve_path(dir, path).ok()
}

/// Resolve `path` to a dcache entry.
///
/// Symbolic links met before the final component are always followed. The
/// final component is followed only when `follow` is true; otherwise a
/// symbolic link is returned as-is. Fails with `ELOOP` when the link chain
/// exceeds `MAX_SYMLINK_DEPTH`.
pub fn lookup_path_follow(path: &str, follow: bool) -> Result<Arc<Dcache>, Error> {
    resolve_path_follow(None, path, follow)
}

fn resolve_path_follow(
    dir: Option<&Arc<Dcache>>,
    path: &str,
    follow: bool,
) -> Result<Arc<Dcache>, Error> {
    let root = get_root_for_current();
    match FilePath::new(path) {
        FilePath::Absolute(path) => lookup_in_dir(&root, root.clone(), path, follow),
        FilePath::Relative(path) => {
            let dir = match dir {
                Some(dir) => dir.clone(),
                None => get_working_dir(),
            };
            lookup_in_dir(&root, dir, path, follow)
        }
    }
}

/// Split `path` into its parent directory and final name.
///
/// A relative `path` is resolved against `dir` when given, else against the
/// owning process's cwd. An absolute `path` always starts at the process
/// root and ignores `dir`.
pub fn find_parent_and_name_in<'a>(
    dir: Option<&Arc<Dcache>>,
    path: &'a str,
) -> Option<(Arc<Dcache>, &'a str)> {
    match FilePath::new(path) {
        FilePath::Relative(path) => {
            let (parent, name) = split_path(path)?;
            let dir = match dir {
                Some(dir) => dir.clone(),
                None => get_working_dir(),
            };
            let root = get_root_for_current();
            let parent = lookup_in_dir(&root, dir, parent, true).ok()?;
            Some((parent, name))
        }
        FilePath::Absolute(path) => {
            let (parent, name) = split_path(path)?;
            let root = get_root_for_current();
            let parent = lookup_in_dir(&root, root.clone(), parent, true).ok()?;
            Some((parent, name))
        }
    }
}

pub fn find_parent_and_name(path: &str) -> Option<(Arc<Dcache>, &str)> {
    find_parent_and_name_in(None, path)
}

pub fn open_path(path: &str, flags: i32, mode: mode_t) -> Result<File, Error> {
    open_path_at(None, path, flags, mode)
}

/// Open `path`, resolving a relative one against `dir`.
///
/// `dir` behaves as in [`resolve_path`]: `None` means the owning process's
/// cwd, and an absolute `path` ignores it. `flags` must carry a valid access
/// mode; the caller rejects unsupported bits.
pub fn open_path_at(
    dir: Option<&Arc<Dcache>>,
    path: &str,
    flags: i32,
    mode: mode_t,
) -> Result<File, Error> {
    // Linux reports `ENOENT` for an empty path, while `lookup_in_dir`
    // resolves it to the starting directory itself.
    if path.is_empty() {
        return Err(code::ENOENT);
    }
    let open_flags = OpenFlags::from_bits_truncate(flags);
    let access_mode = AccessMode::from(flags);
    let follow = !open_flags.contains(OpenFlags::O_NOFOLLOW);
    let dcache = match resolve_path_follow(dir, path, follow) {
        Ok(dcache) => {
            if dcache.type_() == InodeFileType::SymLink {
                return Err(code::ELOOP);
            }
            if open_flags.contains(OpenFlags::O_CREAT) && open_flags.contains(OpenFlags::O_EXCL) {
                return Err(code::EEXIST);
            }
            if open_flags.contains(OpenFlags::O_DIRECTORY)
                && dcache.type_() != InodeFileType::Directory
            {
                return Err(code::ENOTDIR);
            }
            dcache
        }
        Err(err) => {
            // Only a missing final component may be created. A dangling
            // symbolic link, a link loop or a non-directory in the middle of
            // the path keeps its own error.
            if !open_flags.contains(OpenFlags::O_CREAT) || err != code::ENOENT {
                return Err(err);
            }
            if open_flags.contains(OpenFlags::O_DIRECTORY) || path.ends_with('/') {
                return Err(code::ENOTDIR);
            }
            let Some((parent, name)) = find_parent_and_name_in(dir, path) else {
                return Err(code::ENOENT);
            };
            if !parent.mode().is_writable() {
                return Err(code::EACCES);
            }

            parent.new_child(name, InodeFileType::Regular, InodeMode::from(mode), || None)?
        }
    };
    // Linux applies O_TRUNC only to regular files. Device nodes and other
    // special files ignore it, which allows shell redirection such as
    // `echo 1 > /dev/led_b` to open a character device successfully.
    if open_flags.contains(OpenFlags::O_TRUNC)
        && access_mode.is_writable()
        && dcache.type_().is_regular_file()
    {
        dcache.inode().resize(0)?;
    }

    let file = File::new(dcache, AccessMode::from(flags), open_flags)?;
    Ok(file)
}

/// Split path into parent directory and filename
/// Returns (parent_path, file_name) or None
pub fn split_path(path: &str) -> Option<(&str, &str)> {
    if path.is_empty() {
        return None;
    }

    let (path_clean, end_with_slash) = match path.strip_suffix('/') {
        Some(p) => (p, true),
        None => (path, false),
    };

    if path_clean.is_empty() {
        return Some(("/", "."));
    }

    match path_clean.rsplit_once('/') {
        Some((parent, name)) => {
            let parent = if parent.is_empty() { "/" } else { parent };
            let name = if end_with_slash {
                &path[parent.len() + 1..]
            } else {
                name
            };
            Some((parent, name))
        }
        None => Some((".", path_clean)),
    }
}

/// Normalize path by removing "." and ".."
/// Returns normalized path or None
pub fn normalize_path(path: &str) -> Option<String> {
    if path.is_empty() {
        return None;
    }

    let is_absolute = path.starts_with('/');
    let mut result = String::with_capacity(path.len());
    let mut skip_count = 0;

    // Process path components in reverse order to handle ".." correctly
    for component in path.split('/').rev() {
        match component {
            "" | "." => continue,
            ".." => {
                skip_count += 1;
            }
            _ => {
                if skip_count > 0 {
                    skip_count -= 1;
                } else {
                    if !result.is_empty() {
                        result.insert(0, '/');
                    }
                    result.insert_str(0, component);
                }
            }
        }
    }

    // Handle remaining ".." for relative paths
    if !is_absolute {
        for _ in 0..skip_count {
            if !result.is_empty() {
                result.insert(0, '/');
            }
            result.insert_str(0, "..");
        }
    }

    // Handle empty result
    if result.is_empty() {
        result = if is_absolute {
            String::from("/")
        } else {
            String::from(".")
        };
    } else if is_absolute {
        result.insert(0, '/');
    }

    Some(result)
}

/// Join two paths
/// If path is absolute path then return path directly
pub fn join_path(base: &str, path: &str) -> Option<String> {
    if base.is_empty() {
        return normalize_path(path);
    }

    if path.starts_with('/') {
        return normalize_path(path);
    }

    let mut joined = String::from(base);
    if !base.ends_with('/') {
        joined.push('/');
    }
    joined.push_str(path);

    normalize_path(&joined)
}

/// Check if the path is valid
pub fn is_valid_path(path: &str) -> bool {
    if path.is_empty() {
        return false;
    }

    if path == "/" {
        return true;
    }

    let mut iter = path.split('/');

    // Handle absolute path
    if path.starts_with('/') {
        // First component should be empty for absolute path
        if !iter.next().unwrap_or("").is_empty() {
            return false;
        }
    }

    for component in iter {
        if component.is_empty() || component.contains('\0') {
            return false;
        }
    }

    true
}

/// One component lookup, bounded at `root`.
///
/// `..` at `root` stays at `root`, so no path walk escapes the owning
/// process's root anchor (chroot-equivalent).
fn lookup_step(
    current: &Arc<Dcache>,
    name: &str,
    root: &Arc<Dcache>,
) -> Result<Arc<Dcache>, Error> {
    if name == ".." && Arc::ptr_eq(current, root) {
        return Ok(current.clone());
    }
    current.lookup(name)
}

/// Resolve `path` starting from the directory `dir`.
///
/// `dir` must be a directory. An empty `path` resolves to `dir` itself.
/// Absolute symbolic-link targets restart from `root`, and `..` never walks
/// above it. Symbolic links are followed as described on
/// [`lookup_path_follow`].
fn lookup_in_dir(
    root: &Arc<Dcache>,
    dir: Arc<Dcache>,
    path: &str,
    follow: bool,
) -> Result<Arc<Dcache>, Error> {
    let mut current = dir;
    // Path still to walk. A symbolic link replaces it with its own target
    // followed by whatever was left, so it has to be an owned string.
    let mut rest = String::from(path);
    let mut cursor = 0usize;
    let mut depth = 0usize;

    loop {
        let Some((name, next)) = next_component(&rest, cursor) else {
            return Ok(current);
        };
        cursor = next;
        let has_more = peek_has_component(&rest, cursor);
        let entry = lookup_step(&current, name, root)?;
        let is_symlink = entry.type_() == InodeFileType::SymLink;
        if !is_symlink || (!follow && !has_more) {
            if has_more && entry.type_() != InodeFileType::Directory {
                return Err(code::ENOTDIR);
            }
            current = entry;
            continue;
        }

        // Follow the symbolic link: its target takes the place of the link.
        depth += 1;
        if depth > MAX_SYMLINK_DEPTH {
            return Err(code::ELOOP);
        }
        let target = read_symlink(&entry)?;
        rest = if has_more {
            let tail = rest[cursor..].trim_start_matches('/');
            alloc::format!("{target}/{tail}")
        } else {
            target
        };
        cursor = 0;
        // A relative target is resolved against the directory containing
        // the link; an absolute one restarts at the root.
        if rest.starts_with('/') {
            current = root.clone();
        } else {
            current = entry.parent().unwrap_or_else(|| root.clone());
        }
    }
}

/// Split off the first path component of `rest` at or after `cursor`.
///
/// Returns the component and the offset just past its separating `/`, or
/// `None` when nothing is left.
fn next_component(rest: &str, cursor: usize) -> Option<(&str, usize)> {
    let trimmed = rest[cursor..].trim_start_matches('/');
    if trimmed.is_empty() {
        return None;
    }
    let start = rest.len() - trimmed.len();
    match trimmed.split_once('/') {
        Some((name, _)) => Some((name, start + name.len() + 1)),
        None => Some((trimmed, rest.len())),
    }
}

/// Whether another component remains in `rest` at or after `cursor`.
fn peek_has_component(rest: &str, cursor: usize) -> bool {
    !rest[cursor..].trim_start_matches('/').is_empty()
}

/// Read the target path of a symbolic link dcache entry.
fn read_symlink(entry: &Arc<Dcache>) -> Result<String, Error> {
    let len = entry.size();
    if len > SYMLINK_MAX {
        return Err(code::ENAMETOOLONG);
    }
    let mut buf = alloc::vec![0u8; len];
    let n = entry.inode().readlink(&mut buf)?;
    if n > buf.len() {
        return Err(code::EIO);
    }
    buf.truncate(n);
    let target = String::from_utf8(buf).map_err(|_| code::EIO)?;
    if target.is_empty() {
        return Err(code::ENOENT);
    }
    Ok(target)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vfs::{fs::FileSystem, inode::InodeOps};
    use alloc::{format, string::ToString};
    use blueos_test_macro::test;
    #[cfg(use_defmt)]
    use defmt::println;
    #[cfg(not(use_defmt))]
    use semihosting::println;

    /// Build a tmpfs directory tree with symbolic links for resolver tests.
    fn symlink_tree() -> Arc<Dcache> {
        use crate::vfs::tmpfs::TmpFileSystem;
        let fs = TmpFileSystem::new();
        let root = Dcache::new_root(fs.root_inode());
        let dir = root
            .new_child(
                "dir",
                InodeFileType::Directory,
                InodeMode::from(0o755),
                || None,
            )
            .unwrap();
        dir.new_child(
            "real",
            InodeFileType::Regular,
            InodeMode::from(0o644),
            || None,
        )
        .unwrap();
        dir.new_symlink("to_real", "real").unwrap();
        dir.new_symlink("to_root", "/").unwrap();
        dir.new_symlink("up", "../dir/real").unwrap();
        root.new_symlink("abs", "/dir/real").unwrap();
        root.new_symlink("rel", "dir/real").unwrap();
        root.new_symlink("through", "/dir").unwrap();
        root.new_symlink("chain", "rel").unwrap();
        root.new_symlink("loop_a", "loop_b").unwrap();
        root.new_symlink("loop_b", "loop_a").unwrap();
        root.new_symlink("dangling", "missing").unwrap();
        // Inodes only hold a weak reference to the filesystem, so keep it
        // alive for tests that create entries after the fixture returned.
        core::mem::forget(fs);
        root
    }

    fn from_root(root: &Arc<Dcache>, path: &str, follow: bool) -> Result<Arc<Dcache>, Error> {
        lookup_in_dir(root, root.clone(), path, follow)
    }

    /// Resolve `path` and identify the result by the path of the real entry
    /// it shares an inode with.
    fn resolve(root: &Arc<Dcache>, path: &str) -> Result<String, Error> {
        let entry = from_root(root, path, true)?;
        for probe in ["dir", "dir/real"] {
            if let Ok(other) = from_root(root, probe, true)
                && Arc::ptr_eq(other.inode(), entry.inode())
            {
                return Ok(probe.to_string());
            }
        }
        if Arc::ptr_eq(root.inode(), entry.inode()) {
            return Ok("/".to_string());
        }
        Ok(format!("<other {:?}>", entry.type_()))
    }

    fn inode_of(root: &Arc<Dcache>, path: &str, follow: bool) -> Arc<dyn InodeOps> {
        from_root(root, path, follow).unwrap().inode().clone()
    }

    #[test]
    fn symlink_final_component_is_followed() {
        let root = symlink_tree();
        assert_eq!(resolve(&root, "abs").unwrap(), "dir/real");
        assert_eq!(resolve(&root, "rel").unwrap(), "dir/real");
        assert_eq!(resolve(&root, "chain").unwrap(), "dir/real");
        assert_eq!(resolve(&root, "dir/to_real").unwrap(), "dir/real");
    }

    #[test]
    fn symlink_target_is_relative_to_link_directory() {
        let root = symlink_tree();
        // `up` lives in /dir, so `..` is resolved from /dir, not from /.
        assert_eq!(resolve(&root, "dir/up").unwrap(), "dir/real");
        assert_eq!(resolve(&root, "dir/to_root/dir/real").unwrap(), "dir/real");
    }

    #[test]
    fn symlink_in_middle_of_path_is_followed() {
        let root = symlink_tree();
        assert_eq!(resolve(&root, "through/real").unwrap(), "dir/real");
        assert_eq!(resolve(&root, "through/to_real").unwrap(), "dir/real");
    }

    #[test]
    fn symlink_without_follow_returns_link_itself() {
        let root = symlink_tree();
        let link = from_root(&root, "abs", false).unwrap();
        assert_eq!(link.type_(), InodeFileType::SymLink);
        // Intermediate links are always followed, even without `follow`.
        let real = from_root(&root, "through/real", false).unwrap();
        assert_eq!(real.type_(), InodeFileType::Regular);
    }

    #[test]
    fn symlink_loop_reports_eloop() {
        let root = symlink_tree();
        assert_eq!(resolve(&root, "loop_a"), Err(code::ELOOP));
    }

    #[test]
    fn dangling_symlink_reports_enoent() {
        let root = symlink_tree();
        assert_eq!(resolve(&root, "dangling"), Err(code::ENOENT));
        assert_eq!(resolve(&root, "dangling/x"), Err(code::ENOENT));
    }

    #[test]
    fn non_directory_in_middle_reports_enotdir() {
        let root = symlink_tree();
        assert_eq!(resolve(&root, "dir/real/x"), Err(code::ENOTDIR));
        // A link to a file cannot be traversed further.
        assert_eq!(resolve(&root, "abs/x"), Err(code::ENOTDIR));
    }

    #[test]
    fn plain_lookup_is_unchanged() {
        let root = symlink_tree();
        assert_eq!(resolve(&root, "").unwrap(), "/");
        assert_eq!(resolve(&root, "dir").unwrap(), "dir");
        assert_eq!(resolve(&root, "dir/real").unwrap(), "dir/real");
        assert_eq!(resolve(&root, "./dir//real").unwrap(), "dir/real");
        assert_eq!(resolve(&root, "missing"), Err(code::ENOENT));
    }

    #[test]
    fn readlink_exposes_target_bytes() {
        let root = symlink_tree();
        let mut buf = [0u8; 64];
        let link = inode_of(&root, "abs", false);
        let n = link.readlink(&mut buf).unwrap();
        assert_eq!(&buf[..n], b"/dir/real");
        // A short buffer yields a truncated target rather than an error.
        let n = link.readlink(&mut buf[..4]).unwrap();
        assert_eq!(&buf[..n], b"/dir");
        // Regular files are not symbolic links.
        assert_eq!(
            inode_of(&root, "dir/real", true).readlink(&mut buf),
            Err(code::EINVAL)
        );
    }

    #[test]
    fn test_is_valid_path() {
        // Valid paths
        assert!(is_valid_path("/"));
        assert!(is_valid_path("/usr"));
        assert!(is_valid_path("/usr/bin"));
        assert!(is_valid_path("usr/bin"));
        assert!(is_valid_path("./usr/bin"));
        assert!(is_valid_path("../usr/bin"));

        // Invalid paths
        assert!(!is_valid_path(""));
        assert!(!is_valid_path("//"));
        assert!(!is_valid_path("/usr//bin"));
        assert!(!is_valid_path("/usr/\0bin"));
        assert!(!is_valid_path("usr//bin"));
    }

    #[test]
    fn test_normalize_path() {
        // Absolute paths
        assert_eq!(normalize_path("/"), Some("/".to_string()));
        assert_eq!(normalize_path("/usr/bin"), Some("/usr/bin".to_string()));
        assert_eq!(normalize_path("/usr/./bin"), Some("/usr/bin".to_string()));
        assert_eq!(normalize_path("/usr/../bin"), Some("/bin".to_string()));
        assert_eq!(normalize_path("/usr/../../bin"), Some("/bin".to_string()));

        // Relative paths
        assert_eq!(normalize_path("usr/bin"), Some("usr/bin".to_string()));
        assert_eq!(normalize_path("./usr/bin"), Some("usr/bin".to_string()));
        assert_eq!(normalize_path("../usr/bin"), Some("../usr/bin".to_string()));
        assert_eq!(normalize_path("usr/./bin"), Some("usr/bin".to_string()));
        assert_eq!(normalize_path("usr/../bin"), Some("bin".to_string()));

        // Edge cases
        assert_eq!(normalize_path(""), None);
        assert_eq!(normalize_path("."), Some(".".to_string()));
        assert_eq!(normalize_path(".."), Some("..".to_string()));
    }

    #[test]
    fn test_split_path() {
        // Absolute paths
        assert_eq!(split_path("/usr/bin"), Some(("/usr", "bin")));
        assert_eq!(split_path("/usr/bin/"), Some(("/usr", "bin/")));
        assert_eq!(split_path("/usr/bin/test"), Some(("/usr/bin", "test")));
        assert_eq!(split_path("/usr"), Some(("/", "usr")));
        assert_eq!(split_path("/"), Some(("/", ".")));

        // Relative paths
        assert_eq!(split_path("usr/bin"), Some(("usr", "bin")));
        assert_eq!(split_path("usr/bin/"), Some(("usr", "bin/")));
        assert_eq!(split_path("usr/bin/test"), Some(("usr/bin", "test")));
        assert_eq!(split_path("bin"), Some((".", "bin")));

        // Edge cases
        assert_eq!(split_path(""), None);
    }

    /// Open `path` with `open_path_at`, relative to `dir`.
    fn open_in(dir: &Arc<Dcache>, path: &str, flags: i32) -> Result<File, Error> {
        open_path_at(Some(dir), path, flags, 0o644)
    }

    fn dir_child(dir: &Arc<Dcache>, name: &str) -> Arc<Dcache> {
        dir.new_child(
            name,
            InodeFileType::Directory,
            InodeMode::from(0o755),
            || None,
        )
        .unwrap()
    }

    /// Assert that opening `path` under `dir` fails with `err`.
    fn assert_open_err(dir: &Arc<Dcache>, path: &str, flags: i32, err: Error) {
        assert_eq!(open_in(dir, path, flags).err(), Some(err));
    }

    #[test]
    fn open_path_at_resolves_relative_to_dir() {
        let root = symlink_tree();
        let dir = from_root(&root, "dir", true).unwrap();
        let real = inode_of(&root, "dir/real", true);

        let file = open_in(&dir, "real", libc::O_RDONLY).unwrap();
        assert!(Arc::ptr_eq(file.dcache().inode(), &real));
        // Symbolic links inside `dir` are still followed.
        let file = open_in(&dir, "to_real", libc::O_RDONLY).unwrap();
        assert!(Arc::ptr_eq(file.dcache().inode(), &real));
        // Names that only exist at the tree root are not visible from `dir`.
        assert_open_err(&dir, "abs", libc::O_RDONLY, code::ENOENT);
        assert_open_err(&dir, "missing", libc::O_RDONLY, code::ENOENT);
    }

    #[test]
    fn open_path_at_ignores_dir_for_absolute_path() {
        let root = symlink_tree();
        let dir = from_root(&root, "dir", true).unwrap();
        // The tree is not the global root, so an absolute path into it fails
        // even though `dir` could reach the same file.
        assert_open_err(&dir, "/dir/real", libc::O_RDONLY, code::ENOENT);
        // `/dev` lives in the global root, which `dir` does not contain.
        assert_eq!(dir.lookup("dev").err(), Some(code::ENOENT));
        let file = open_in(&dir, "/dev", libc::O_RDONLY).unwrap();
        assert!(get_root_dir().lookup("dev").is_ok());
        assert_eq!(file.dcache().type_(), InodeFileType::Directory);
        assert!(!Arc::ptr_eq(file.dcache().inode(), dir.inode()));
    }

    #[test]
    fn open_path_at_creates_under_dir() {
        let root = symlink_tree();
        let dir = from_root(&root, "dir", true).unwrap();

        let file = open_in(&dir, "created", libc::O_CREAT | libc::O_WRONLY).unwrap();
        assert_eq!(file.dcache().type_(), InodeFileType::Regular);
        assert!(dir.lookup("created").is_ok());
        // The new file hangs off `dir`, not off the tree root.
        assert_eq!(root.lookup("created").err(), Some(code::ENOENT));

        // Existing file, no O_CREAT: plain open.
        assert!(open_in(&dir, "created", libc::O_WRONLY).is_ok());
        // Existing file, O_CREAT | O_EXCL: refused.
        assert_open_err(
            &dir,
            "created",
            libc::O_CREAT | libc::O_WRONLY | libc::O_EXCL,
            code::EEXIST,
        );
    }

    #[test]
    fn open_path_at_flag_errors() {
        let root = symlink_tree();
        let dir = from_root(&root, "dir", true).unwrap();

        assert_open_err(
            &dir,
            "to_real",
            libc::O_RDONLY | libc::O_NOFOLLOW,
            code::ELOOP,
        );
        assert_open_err(
            &dir,
            "real",
            libc::O_RDONLY | libc::O_DIRECTORY,
            code::ENOTDIR,
        );
        assert_open_err(
            &dir,
            "newdir",
            libc::O_CREAT | libc::O_WRONLY | libc::O_DIRECTORY,
            code::ENOTDIR,
        );
        assert_open_err(&dir, "", libc::O_RDONLY, code::ENOENT);
    }

    #[test]
    fn find_parent_and_name_in_starts_at_dir() {
        let root = symlink_tree();
        let dir = from_root(&root, "dir", true).unwrap();
        let sub = dir_child(&dir, "sub");

        let (parent, name) = find_parent_and_name_in(Some(&dir), "sub/x").unwrap();
        assert!(Arc::ptr_eq(&parent, &sub));
        assert_eq!(name, "x");

        // The starting directory decides which `dir` the parent resolves to.
        let (parent, name) = find_parent_and_name_in(Some(&root), "dir/x").unwrap();
        assert!(Arc::ptr_eq(&parent, &dir));
        assert_eq!(name, "x");

        // A bare name splits against the starting directory itself.
        let (parent, name) = find_parent_and_name_in(Some(&dir), "real").unwrap();
        assert!(Arc::ptr_eq(&parent, &dir));
        assert_eq!(name, "real");

        // An absolute path ignores the starting directory.
        let (parent, name) = find_parent_and_name_in(Some(&dir), "/dev").unwrap();
        assert!(!Arc::ptr_eq(&parent, &dir));
        assert_eq!(name, "dev");

        assert!(find_parent_and_name_in(Some(&dir), "missing/x").is_none());
        assert!(find_parent_and_name_in(Some(&dir), "").is_none());
    }

    #[test]
    fn test_join_path() {
        // Absolute paths
        assert_eq!(join_path("/usr", "/bin"), Some("/bin".to_string()));
        assert_eq!(join_path("/usr", "bin"), Some("/usr/bin".to_string()));
        assert_eq!(join_path("/usr/", "bin"), Some("/usr/bin".to_string()));

        // Relative paths
        assert_eq!(join_path("usr", "bin"), Some("usr/bin".to_string()));
        assert_eq!(join_path("usr/", "bin"), Some("usr/bin".to_string()));
        assert_eq!(join_path(".", "bin"), Some("bin".to_string()));
        assert_eq!(join_path("..", "bin"), Some("../bin".to_string()));

        // Edge cases
        assert_eq!(join_path("", "bin"), Some("bin".to_string()));
    }
}
