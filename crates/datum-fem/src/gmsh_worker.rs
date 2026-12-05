//! Run the embedded worker with no dependency on a second installed executable.

use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Duration;

use crate::error::{FemError, Stage};
#[cfg(target_os = "linux")]
use crate::process::RunError;
use crate::process::{run_bounded, RunOutput};

#[cfg(windows)]
static IMAGE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/datum-gmsh-worker.exe"));
#[cfg(not(windows))]
static IMAGE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/datum-gmsh-worker"));

pub(crate) enum Worker {
    #[cfg(target_os = "linux")]
    Memory {
        // Keep the worker executable alive until its child has finished.
        _image: std::fs::File,
        executable: PathBuf,
    },
    Disk {
        _directory: tempfile::TempDir,
        executable: PathBuf,
    },
}

impl Worker {
    pub(crate) fn new() -> io::Result<Self> {
        // Linux can execute a file descriptor even when the mesh scratch
        // directory is mounted noexec.
        #[cfg(target_os = "linux")]
        if let Ok((_image, executable)) = memory_image() {
            return Ok(Self::Memory { _image, executable });
        }
        Self::disk()
    }

    fn disk() -> io::Result<Self> {
        let mut builder = tempfile::Builder::new();
        builder.prefix("datum-gmsh-worker-");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            builder.permissions(std::fs::Permissions::from_mode(0o700));
        }
        // The extracted program's application directory is private, even
        // when the OS temporary root is shared.
        let directory = builder.tempdir()?;
        let executable = directory
            .path()
            .join(format!("worker{}", std::env::consts::EXE_SUFFIX));
        let mut options = std::fs::OpenOptions::new();
        options.write(true).create_new(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            options.mode(0o700);
        }
        options.open(&executable)?.write_all(IMAGE)?;
        Ok(Self::Disk {
            _directory: directory,
            executable,
        })
    }

    pub(crate) fn run(
        &self,
        stage: Stage,
        library: &Path,
        directory: &Path,
        limit: Duration,
    ) -> Result<RunOutput, FemError> {
        let (action, stem) = match stage {
            Stage::VersionProbe => ("probe", "probe"),
            Stage::Mesh => ("mesh", "gmsh"),
            Stage::Solve => unreachable!("the Gmsh worker only meshes"),
        };
        let run = |program: &Path| {
            let mut command = Command::new(program);
            command
                .args([Path::new(action), library])
                .env("GMSH_HOME", ".");
            run_bounded(command, directory, stem, stage, limit)
        };
        match self {
            #[cfg(target_os = "linux")]
            Self::Memory { executable, .. } => match run(executable) {
                // Some sandboxes allow creating an executable memfd but block
                // executing through procfs. Retry only when no child started.
                Err(RunError::Spawn { source, .. })
                    if matches!(
                        source.kind(),
                        io::ErrorKind::PermissionDenied | io::ErrorKind::NotFound
                    ) =>
                {
                    let disk = Self::disk().map_err(|error| {
                        FemError::io("prepare Gmsh library worker in temporary directory", error)
                    })?;
                    disk.run(stage, library, directory, limit)
                }
                result => result.map_err(FemError::from),
            },
            Self::Disk { executable, .. } => run(executable).map_err(FemError::from),
        }
    }
}

#[cfg(target_os = "linux")]
fn memory_image() -> io::Result<(std::fs::File, std::path::PathBuf)> {
    use std::os::fd::{AsRawFd, FromRawFd};

    // MFD_EXEC is required on systems that opt in to default noexec memfds.
    // Kernels predating this flag return EINVAL and support the original call.
    let flags = libc::MFD_CLOEXEC;
    let mut fd =
        unsafe { libc::memfd_create(c"datum-gmsh-worker".as_ptr(), flags | libc::MFD_EXEC) };
    if fd < 0 && io::Error::last_os_error().raw_os_error() == Some(libc::EINVAL) {
        fd = unsafe { libc::memfd_create(c"datum-gmsh-worker".as_ptr(), flags) };
    }
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    let mut image = unsafe { std::fs::File::from_raw_fd(fd) };
    image.write_all(IMAGE)?;
    let path = std::path::PathBuf::from(format!("/proc/self/fd/{}", image.as_raw_fd()));
    path.metadata()?;
    Ok((image, path))
}
