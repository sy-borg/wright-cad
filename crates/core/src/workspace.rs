//! Filesystem policy for engine commands.
//!
//! A local engine is unrestricted: a path is whatever the client sent, exactly
//! as before. A hosted engine starts with `--workspace DIR` and then every
//! path a command reads or writes must stay inside that directory. Clients use
//! project-relative paths (`exports/part.stl`); absolute paths, `..` and
//! symlinks that leave the root are rejected.
//!
//! This is defence in depth, not the sandbox. The supervisor still owns the
//! OS-level boundary (container, read-only mounts, no network); the workspace
//! policy keeps a command from touching the rest of that container even when
//! it was written against a local engine.

use std::path::{Component, Path, PathBuf};

use crate::{Error, Result};

/// Where an engine may read and write. `Default` is unrestricted, which keeps
/// every existing caller and test behaving exactly as before.
#[derive(Debug, Clone, Default)]
pub struct Workspace {
    root: Option<PathBuf>,
}

impl Workspace {
    /// No path policy: the caller's path is used verbatim (local engines).
    pub fn unrestricted() -> Self {
        Self::default()
    }

    /// Restrict commands to `root`. The directory is created when missing and
    /// canonicalized so a symlinked root still compares correctly.
    pub fn rooted(root: impl Into<PathBuf>) -> Result<Self> {
        let root = root.into();
        if root.as_os_str().is_empty() {
            return Err(Error::Invalid(
                "workspace path is empty (hint: pass a directory, e.g. --workspace ./project)".into(),
            ));
        }
        std::fs::create_dir_all(&root).map_err(|e| {
            Error::Invalid(format!(
                "cannot create workspace '{}': {e}",
                root.display()
            ))
        })?;
        let root = std::fs::canonicalize(&root).map_err(|e| {
            Error::Invalid(format!(
                "cannot resolve workspace '{}': {e}",
                root.display()
            ))
        })?;
        Ok(Self { root: Some(root) })
    }

    /// The project root, or `None` when unrestricted.
    pub fn root(&self) -> Option<&Path> {
        self.root.as_deref()
    }

    /// Resolve a path the engine is about to read.
    ///
    /// Existing files are canonicalized and checked against the root, so a
    /// symlink cannot redirect a read outside the project. A missing file is
    /// returned as its lexical path inside the root so the reader reports the
    /// real I/O error ("cannot read document ...") instead of a policy error.
    pub fn read(&self, path: &str) -> Result<String> {
        let Some(root) = &self.root else {
            return Ok(path.to_string());
        };
        let joined = join_relative(root, path)?;
        match std::fs::canonicalize(&joined) {
            Ok(canon) => {
                ensure_inside(root, &canon, path)?;
                Ok(canon.to_string_lossy().into_owned())
            },
            Err(_) => Ok(joined.to_string_lossy().into_owned()),
        }
    }

    /// Resolve a path the engine is about to write.
    ///
    /// Missing parent directories inside the workspace are created (hosted
    /// clients should not have to know the directory layout in advance). Each
    /// level is canonicalized before descending, so an existing symlink cannot
    /// carry the write outside the root.
    pub fn write(&self, path: &str) -> Result<String> {
        let Some(root) = &self.root else {
            return Ok(path.to_string());
        };
        let joined = join_relative(root, path)?;
        let file = joined.file_name().ok_or_else(|| {
            Error::Invalid(format!(
                "path '{path}' names no file (hint: include a file name, e.g. exports/part.stl)"
            ))
        })?;
        let parent = joined.parent().unwrap_or(root);

        let rel = parent.strip_prefix(root).map_err(|_| {
            Error::Invalid(format!(
                "path '{path}' is outside the workspace (hint: paths are relative to the project root)"
            ))
        })?;
        let mut dir = root.clone();
        for component in rel.components() {
            dir.push(component.as_os_str());
            if !dir.exists() {
                std::fs::create_dir(&dir).map_err(|e| {
                    Error::Invalid(format!(
                        "cannot create workspace directory '{}': {e}",
                        dir.display()
                    ))
                })?;
            }
            let canon = std::fs::canonicalize(&dir).map_err(|e| {
                Error::Invalid(format!(
                    "cannot resolve workspace directory '{}': {e}",
                    dir.display()
                ))
            })?;
            ensure_inside(root, &canon, path)?;
        }

        let target = dir.join(file);
        // Writing through an existing symlink must not escape either.
        if let Ok(canon) = std::fs::canonicalize(&target) {
            ensure_inside(root, &canon, path)?;
        }
        Ok(target.to_string_lossy().into_owned())
    }
}

/// Join a client path under `root`, rejecting anything that could address a
/// different directory.
fn join_relative(root: &Path, path: &str) -> Result<PathBuf> {
    if path.trim().is_empty() {
        return Err(Error::Invalid(
            "path is empty (hint: use a path relative to the project root, e.g. document.wcad)".into(),
        ));
    }
    let requested = Path::new(path);
    if requested.is_absolute() {
        return Err(Error::Invalid(format!(
            "absolute path '{path}' is not allowed in a workspace \
             (hint: paths are relative to the project root, e.g. exports/part.stl)"
        )));
    }
    for component in requested.components() {
        match component {
            Component::Normal(_) | Component::CurDir => {},
            _ => {
                return Err(Error::Invalid(format!(
                    "path '{path}' leaves the workspace \
                     (hint: `..`, roots and drive prefixes are rejected; use a path relative \
                     to the project root)"
                )))
            },
        }
    }
    Ok(root.join(requested))
}

fn ensure_inside(root: &Path, resolved: &Path, requested: &str) -> Result<()> {
    if resolved.starts_with(root) {
        Ok(())
    } else {
        Err(Error::Invalid(format!(
            "path '{requested}' resolves outside the workspace \
             (hint: symlinks may not point outside the project root)"
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    static NEXT: AtomicUsize = AtomicUsize::new(0);

    fn scratch(name: &str) -> PathBuf {
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir()
            .join(format!("wright-workspace-{}-{n}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn unrestricted_passes_paths_through_unchanged() {
        let ws = Workspace::unrestricted();
        assert!(ws.root().is_none());
        assert_eq!(ws.read("relative/a.wcad").unwrap(), "relative/a.wcad");
        assert_eq!(ws.write("/tmp/absolute.stl").unwrap(), "/tmp/absolute.stl");
    }

    #[test]
    fn rooted_reads_stay_inside_and_report_the_absolute_path() {
        let dir = scratch("read");
        std::fs::write(dir.join("a.wcad"), "{}").unwrap();
        let ws = Workspace::rooted(&dir).unwrap();

        let read = ws.read("a.wcad").unwrap();
        assert!(read.ends_with("a.wcad"));
        assert!(Path::new(&read).is_absolute());
        // Missing files keep the lexical path so the reader reports the I/O
        // error, not a policy error.
        let missing = ws.read("nope.wcad").unwrap();
        assert!(Path::new(&missing).starts_with(ws.root().unwrap()));
        assert!(missing.ends_with("nope.wcad"));
    }

    #[test]
    fn rooted_accepts_project_relative_paths_and_creates_parents_on_write() {
        let dir = scratch("write");
        let ws = Workspace::rooted(&dir).unwrap();

        let path = ws.write("exports/part.stl").unwrap();
        assert!(Path::new(&path).starts_with(ws.root().unwrap()));
        assert!(Path::new(&path).parent().unwrap().is_dir());
        std::fs::write(&path, b"solid").unwrap();
        assert_eq!(std::fs::read(dir.join("exports").join("part.stl")).unwrap(), b"solid");
    }

    #[test]
    fn rooted_rejects_absolute_and_parent_paths() {
        let dir = scratch("escape");
        let ws = Workspace::rooted(&dir).unwrap();

        for path in ["/etc/passwd", "../outside.wcad", "a/../../outside.wcad", ""] {
            let read = ws.read(path);
            let write = ws.write(path);
            assert!(read.is_err(), "read accepted '{path}'");
            assert!(write.is_err(), "write accepted '{path}'");
        }
        assert!(!dir.join("..").join("outside.wcad").exists());
    }

    #[cfg(unix)]
    #[test]
    fn rooted_rejects_symlinks_that_leave_the_workspace() {
        let dir = scratch("symlink");
        let outside = scratch("symlink-outside");
        std::fs::write(outside.join("secret.wcad"), "{}").unwrap();
        std::os::unix::fs::symlink(outside.join("secret.wcad"), dir.join("alias.wcad")).unwrap();
        std::os::unix::fs::symlink(&outside, dir.join("outdir")).unwrap();

        let ws = Workspace::rooted(&dir).unwrap();
        assert!(ws.read("alias.wcad").is_err());
        assert!(ws.read("outdir/secret.wcad").is_err());
        assert!(ws.write("outdir/new.stl").is_err());
        assert!(!outside.join("new.stl").exists());
    }

    #[test]
    fn rooted_workspace_can_be_created_on_demand() {
        let dir = scratch("create");
        let nested = dir.join("project");
        let ws = Workspace::rooted(&nested).unwrap();
        assert_eq!(ws.root(), Some(nested.canonicalize().unwrap().as_path()));
    }
}
