//! Project-scoped session descriptors for `Wright.open()`.
//!
//! A TCP server publishes its endpoint under the OS temp directory, keyed by
//! the directory it was started from. Scripts run from that directory (or a
//! subdirectory) can then find a non-default port without an environment
//! variable. The key is a 64-bit FNV-1a hash of the normalized path, which is
//! cheap to reproduce in the stdlib-only Python client and behaves the same
//! on Windows (case-folded, backslash-separated paths) and Unix.
//!
//! Writes are best-effort: a read-only temp directory must not stop the
//! server. Stale descriptors are harmless — the client tries the endpoint,
//! falls back when the connect fails, and removes the file.

use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};

const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

/// FNV-1a over UTF-8 bytes. Kept in lockstep with `_session_key` in
/// `python/wright/client.py`; the unit test pins the value.
fn key(path: &str) -> String {
    let mut hash = FNV_OFFSET;
    for byte in path.as_bytes() {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(FNV_PRIME);
    }
    format!("{hash:016x}")
}

/// Normalize the working directory the way the Python client does:
/// absolute, backslash-separated and case-folded on Windows.
fn normalized_dir(dir: &std::path::Path) -> String {
    let path = dir.to_string_lossy().into_owned();
    #[cfg(windows)]
    {
        return path.replace('/', "\\").to_lowercase();
    }
    #[cfg(not(windows))]
    {
        path
    }
}

fn session_root() -> Option<PathBuf> {
    let root = std::env::var_os("WRIGHT_SESSION_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| std::env::temp_dir().join("wright"));
    if root.as_os_str().is_empty() {
        return None;
    }
    Some(root)
}

#[cfg(test)]
fn session_path(dir: &std::path::Path) -> Option<PathBuf> {
    let root = session_root()?;
    let key = key(&normalized_dir(dir));
    Some(root.join(format!("session-{key}.json")))
}

/// Make sure the session root exists, is a real directory (not a symlink),
/// is owned by the current user, and is private (0700).
fn ensure_private_dir(root: &Path) -> Option<()> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::{DirBuilderExt, MetadataExt};

        match std::fs::symlink_metadata(root) {
            Ok(meta) => {
                if meta.file_type().is_symlink() || !meta.is_dir() {
                    return None;
                }
            },
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                let mut builder = std::fs::DirBuilder::new();
                builder.recursive(true).mode(0o700);
                builder.create(root).ok()?;
            },
            Err(_) => return None,
        }
        let meta = std::fs::symlink_metadata(root).ok()?;
        if meta.file_type().is_symlink() || !meta.is_dir() {
            return None;
        }
        // SAFETY: geteuid has no preconditions.
        let euid = unsafe { libc::geteuid() };
        if meta.uid() != euid || meta.mode() & 0o077 != 0 {
            return None;
        }
        Some(())
    }
    #[cfg(not(unix))]
    {
        std::fs::create_dir_all(root).ok()?;
        let meta = std::fs::symlink_metadata(root).ok()?;
        if !meta.is_dir() || meta.file_type().is_symlink() {
            return None;
        }
        Some(())
    }
}

/// Create a randomly named temporary file exclusively with no-follow
/// semantics and owner-only permissions. Never reuses a predictable name.
fn create_temp(dir: &Path) -> Option<(PathBuf, std::fs::File)> {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    for _ in 0..32 {
        let mut raw = [0u8; 16];
        getrandom::fill(&mut raw).ok()?;
        let mut nonce = String::with_capacity(raw.len() * 2);
        for &b in &raw {
            nonce.push(HEX[(b >> 4) as usize] as char);
            nonce.push(HEX[(b & 0x0f) as usize] as char);
        }
        let tmp = dir.join(format!(".session-{}-{nonce}.tmp", std::process::id()));
        let mut options = OpenOptions::new();
        options.write(true).create_new(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            options.mode(0o600).custom_flags(libc::O_NOFOLLOW);
        }
        match options.open(&tmp) {
            Ok(file) => return Some((tmp, file)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(_) => return None,
        }
    }
    None
}

fn publish_at(root: &Path, cwd: &Path, port: u16) -> Option<PathBuf> {
    ensure_private_dir(root)?;
    let path = root.join(format!("session-{}.json", key(&normalized_dir(cwd))));
    let payload = serde_json::json!({
        "host": "127.0.0.1",
        "port": port,
        "pid": std::process::id(),
        "cwd": cwd.to_string_lossy(),
    });
    let text = serde_json::to_string(&payload).ok()?;
    let (tmp, mut file) = create_temp(root)?;
    let written = file
        .write_all(text.as_bytes())
        .and_then(|_| file.flush());
    drop(file);
    if written.is_err() {
        let _ = std::fs::remove_file(&tmp);
        return None;
    }
    // `rename` replaces an existing file (or symlink itself) on Unix, but
    // not on Windows. Never fall back to a symlink-following write.
    #[cfg(windows)]
    {
        let _ = std::fs::remove_file(&path);
    }
    if std::fs::rename(&tmp, &path).is_err() {
        let _ = std::fs::remove_file(&tmp);
        return None;
    }
    Some(path)
}

/// Publish `port` for the current working directory. Returns the descriptor
/// path when the write succeeded.
pub fn publish(port: u16) -> Option<PathBuf> {
    let cwd = std::env::current_dir().ok()?;
    let root = session_root()?;
    publish_at(&root, &cwd, port)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn key_matches_the_python_client() {
        // Values computed by python/wright/client.py `_session_key`; changing
        // either implementation must change this test.
        assert_eq!(key("C:\\project"), "1b78181f91d7ce21");
        assert_eq!(key("/home/sa/src/wright-cad"), "ca9f27a9e426936c");
    }

    #[test]
    fn descriptor_is_keyed_by_the_project_directory() {
        let root = std::path::Path::new("/tmp/wright-test");
        let a = session_path(root).unwrap();
        let b = session_path(std::path::Path::new("/tmp/wright-test/other")).unwrap();
        assert_ne!(a, b);
        assert!(a.to_string_lossy().contains("session-"));
    }

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "wright-session-{}-{name}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[cfg(unix)]
    #[test]
    fn publish_ignores_predictable_temp_symlinks_and_replaces_descriptor_links() {
        use std::os::unix::fs::PermissionsExt;

        let base = scratch("temp-links");
        let root = base.join("sessions");
        let outside = base.join("outside");
        std::fs::create_dir_all(&root).unwrap();
        std::fs::create_dir_all(&outside).unwrap();
        std::fs::set_permissions(&root, std::fs::Permissions::from_mode(0o700)).unwrap();
        let sentinel = outside.join("sentinel.txt");
        std::fs::write(&sentinel, b"original").unwrap();

        let cwd = base.join("project");
        std::fs::create_dir_all(&cwd).unwrap();
        let key = key(&normalized_dir(&cwd));
        // Both the Rust (tmp<PID>) and Python (.tmp) predictable names used
        // to be followed. Pre-place them as symlinks to the victim.
        std::os::unix::fs::symlink(
            &sentinel,
            root.join(format!("session-{key}.tmp{}", std::process::id())),
        )
        .unwrap();
        std::os::unix::fs::symlink(&sentinel, root.join(format!("session-{key}.tmp"))).unwrap();
        // The published descriptor path itself may also be pre-created as a
        // link; atomic rename must replace the link, not its target.
        std::os::unix::fs::symlink(&sentinel, root.join(format!("session-{key}.json"))).unwrap();

        let published = publish_at(&root, &cwd, 4321).expect("publish");
        assert_eq!(std::fs::read(&sentinel).unwrap(), b"original");
        let meta = std::fs::symlink_metadata(&published).unwrap();
        assert!(!meta.file_type().is_symlink());
        let text = std::fs::read_to_string(&published).unwrap();
        let value: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert_eq!(value["port"], 4321);
        assert_eq!(std::fs::symlink_metadata(&root).unwrap().permissions().mode() & 0o077, 0);
        let _ = std::fs::remove_dir_all(&base);
    }

    #[cfg(unix)]
    #[test]
    fn publish_refuses_a_symlinked_session_directory() {
        let base = scratch("dir-link");
        let outside = base.join("outside");
        std::fs::create_dir_all(&outside).unwrap();
        let root = base.join("sessions");
        std::os::unix::fs::symlink(&outside, &root).unwrap();
        let cwd = base.join("project");
        std::fs::create_dir_all(&cwd).unwrap();

        assert!(publish_at(&root, &cwd, 5000).is_none());
        assert_eq!(std::fs::read_dir(&outside).unwrap().count(), 0);
        let _ = std::fs::remove_dir_all(&base);
    }
}
