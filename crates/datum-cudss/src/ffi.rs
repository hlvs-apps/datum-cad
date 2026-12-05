//! Runtime loading of the CUDA 12/13 runtime and cuDSS 1.x C ABIs. The CPU
//! distribution needs neither NVIDIA headers at build time nor a CUDA driver.
use libloading::Library;
use std::ffi::{c_void, OsString};
use std::path::PathBuf;
use std::sync::OnceLock;

pub(super) type Handle = *mut c_void;
type Status = i32;

pub(super) fn check(status: Status, call: &str) -> Result<(), String> {
    if status == 0 {
        Ok(())
    } else {
        Err(format!("{call} returned status {status}"))
    }
}

#[cfg(not(windows))]
fn open_library(path: &std::ffi::OsStr) -> Result<Library, String> {
    unsafe { Library::new(path) }.map_err(|error| error.to_string())
}

#[cfg(windows)]
fn open_library(path: &std::ffi::OsStr) -> Result<Library, String> {
    use libloading::os::windows::{
        Library as WindowsLibrary, LOAD_LIBRARY_SEARCH_DEFAULT_DIRS,
        LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR,
    };
    use std::os::windows::ffi::OsStrExt;
    use std::path::Path;

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn AddDllDirectory(path: *const u16) -> *mut c_void;
        fn RemoveDllDirectory(cookie: *mut c_void) -> i32;
    }

    struct DllDirectory(*mut c_void);
    impl Drop for DllDirectory {
        fn drop(&mut self) {
            unsafe { RemoveDllDirectory(self.0) };
        }
    }

    let load = |path: &Path| unsafe {
        let flags = LOAD_LIBRARY_SEARCH_DEFAULT_DIRS
            | if path.is_absolute() {
                LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR
            } else {
                0
            };
        WindowsLibrary::load_with_flags(path, flags).map(Library::from)
    };
    let path = Path::new(path);
    let bare = path.file_name() == Some(path.as_os_str());
    let path = if bare {
        path.to_path_buf()
    } else {
        std::path::absolute(path).map_err(|error| error.to_string())?
    };
    let mut error = match load(&path) {
        Ok(library) => return Ok(library),
        Err(error) => error,
    };

    let search = std::env::var_os("PATH").unwrap_or_default();
    let cwd = std::env::current_dir()
        .and_then(std::fs::canonicalize)
        .map_err(|error| error.to_string())?;
    let path_dirs: Vec<_> = std::env::split_paths(&search)
        .filter(|dir| dir.is_absolute())
        .filter(|dir| dir.canonicalize().is_ok_and(|resolved| resolved != cwd))
        .collect();
    let from_path = if bare {
        path_dirs
            .iter()
            .map(|dir| dir.join(&path))
            .find(|p| p.is_file())
    } else {
        None
    };
    let installed = from_path.as_deref().unwrap_or(&path);
    if from_path.is_some() {
        match load(installed) {
            Ok(library) => return Ok(library),
            Err(err) => error = err,
        }
    }

    // NVIDIA supports separate cuDSS and CUDA Toolkit directories on PATH.
    // Retry with one toolkit directory at a time for imports such as NVRTC.
    let pinned_runtime = std::env::var_os("DATUM_CUDART_LIBRARY").map(PathBuf::from);
    let pinned_dir = pinned_runtime
        .as_deref()
        .filter(|path| path.is_absolute())
        .and_then(Path::parent);
    let toolkit = std::env::var_os("CUDA_PATH").map(PathBuf::from);
    let toolkit_bins = toolkit
        .filter(|path| path.is_absolute())
        .into_iter()
        .flat_map(|path| [path.join("bin"), path.join("bin").join("x64")]);
    let names = [
        "cudart64_12.dll",
        "cudart64_13.dll",
        "cublas64_12.dll",
        "cublas64_13.dll",
        "nvrtc64_120_0.dll",
        "nvrtc64_130_0.dll",
    ];
    let path_toolkits = path_dirs
        .into_iter()
        .filter(|dir| names.iter().any(|name| dir.join(name).is_file()));
    let dependency_dirs = pinned_dir
        .into_iter()
        .map(Path::to_path_buf)
        .chain(toolkit_bins)
        .chain(path_toolkits);
    for directory in
        dependency_dirs.filter(|dir| dir.canonicalize().is_ok_and(|resolved| resolved != cwd))
    {
        let wide: Vec<u16> = directory.as_os_str().encode_wide().chain([0]).collect();
        let cookie = unsafe { AddDllDirectory(wide.as_ptr()) };
        if !cookie.is_null() {
            let _directory = DllDirectory(cookie);
            match load(installed) {
                Ok(library) => return Ok(library),
                Err(err) => error = err,
            }
        }
    }
    Err(error.to_string())
}

// Signatures from cuda_runtime_api.h and cudss.h (NVIDIA cuDSS 1.0).
macro_rules! api {
    ($name:ident { $( $field:ident ($($arg:ty),*) ),+ $(,)? }) => {
        #[allow(non_snake_case)]
        pub(super) struct $name {
            $( pub $field: unsafe extern "system" fn($($arg),*) -> Status, )+
            _library: Library,
        }

        impl $name {
            fn open(path: &std::ffi::OsStr) -> Result<Self, String> {
                // All symbol pointers remain valid for the lifetime of the library, held
                // alongside them. Only load versioned runtime libraries.
                let library = open_library(path).map_err(|e| format!("loading {path:?}: {e}"))?;
                Ok(Self {
                    $( $field: unsafe {
                        *library.get(concat!(stringify!($field), "\0").as_bytes()).map_err(|e| e.to_string())?
                    }, )+
                    _library: library,
                })
            }
        }
    };
}

api!(Runtime {
    cudaMalloc(*mut Handle, usize),
    cudaFree(Handle),
    cudaMemset(Handle, i32, usize),
    cudaMemcpy(Handle, *const c_void, usize, i32),
    cudaGetDevice(*mut i32),
    cudaSetDevice(i32),
    cudaDeviceGetAttribute(*mut i32, i32, i32),
    cudaDriverGetVersion(*mut i32),
    cudaRuntimeGetVersion(*mut i32),
    cudaStreamCreateWithFlags(*mut Handle, u32),
    cudaStreamDestroy(Handle),
    cudaStreamSynchronize(Handle),
    cudaMemcpyAsync(Handle, *const c_void, usize, i32, Handle),
});

api!(Solver {
    cudssGetProperty(i32, *mut i32),
    cudssCreate(*mut Handle),
    cudssDestroy(Handle),
    cudssSetStream(Handle, Handle),
    cudssConfigCreate(*mut Handle),
    cudssConfigDestroy(Handle),
    cudssConfigSet(Handle, i32, *const c_void, usize),
    cudssDataCreate(Handle, *mut Handle),
    cudssDataDestroy(Handle, Handle),
    cudssDataGet(Handle, Handle, i32, Handle, usize, *mut usize),
    cudssMatrixCreateDn(*mut Handle, i64, i64, i64, *const c_void, i32, i32),
    cudssMatrixCreateCsr(*mut Handle, i64, i64, i64, *const c_void, *const c_void, *const c_void,
                         *const c_void, i32, i32, i32, i32, i32, i32),
    cudssMatrixDestroy(Handle),
    cudssExecute(Handle, i32, Handle, Handle, Handle, Handle, Handle),
});

api!(Blas {
    cublasCreate_v2(*mut Handle), cublasDestroy_v2(Handle), cublasSetStream_v2(Handle, Handle),
    cublasGetProperty(i32,*mut i32),
    cublasDdot_v2(Handle,i32,Handle,i32,Handle,i32,*mut f64),
    cublasDaxpy_v2(Handle,i32,*const f64,Handle,i32,Handle,i32),
    cublasDscal_v2(Handle,i32,*const f64,Handle,i32),
    cublasDdgmm(Handle,i32,i32,i32,Handle,i32,Handle,i32,Handle,i32),
});

api!(Sparse {
    cusparseCreate(*mut Handle), cusparseDestroy(Handle), cusparseSetStream(Handle,Handle),
    cusparseGetProperty(i32,*mut i32),
    cusparseCreateCsr(*mut Handle,i64,i64,i64,Handle,Handle,Handle,i32,i32,i32,i32),
    cusparseDestroySpMat(Handle), cusparseCreateDnVec(*mut Handle,i64,Handle,i32),
    cusparseDestroyDnVec(Handle), cusparseDnVecSetValues(Handle,Handle),
    cusparseSpMV_bufferSize(Handle,i32,*const f64,Handle,Handle,*const f64,Handle,i32,i32,*mut usize),
    cusparseSpMV(Handle,i32,*const f64,Handle,Handle,*const f64,Handle,i32,i32,Handle),
});

pub(super) struct KrylovApi {
    pub blas: Blas,
    pub sparse: Sparse,
}

fn krylov_library_names(cuda_major: i32) -> [String; 2] {
    let name = |library: &str, abi_major: i32| {
        if cfg!(windows) {
            format!("{library}64_{abi_major}.dll")
        } else {
            format!("lib{library}.so.{abi_major}")
        }
    };
    // Both CUDA 12 and 13 ship cuSPARSE with ABI major 12.
    [name("cublas", cuda_major), name("cusparse", 12)]
}

impl KrylovApi {
    pub fn get(api: &Api) -> Result<&'static Self, String> {
        static LIBS: OnceLock<Result<KrylovApi, String>> = OnceLock::new();
        LIBS.get_or_init(|| {
            let mut runtime = 0;
            check(
                unsafe { (api.cuda.cudaRuntimeGetVersion)(&mut runtime) },
                "cudaRuntimeGetVersion",
            )?;
            let [blas, sparse] = krylov_library_names(runtime / 1000);
            Ok(Self {
                blas: Blas::open(blas.as_ref())?,
                sparse: Sparse::open(sparse.as_ref())?,
            })
        })
        .as_ref()
        .map_err(Clone::clone)
    }

    fn identity(&self) -> Result<String, String> {
        let mut b = [0; 3];
        let mut s = [0; 3];
        for i in 0..3 {
            check(
                unsafe { (self.blas.cublasGetProperty)(i as i32, &mut b[i]) },
                "cublasGetProperty",
            )?;
            check(
                unsafe { (self.sparse.cusparseGetProperty)(i as i32, &mut s[i]) },
                "cusparseGetProperty",
            )?;
        }
        Ok(format!(
            "blas{}.{}.{}-sparse{}.{}.{}",
            b[0], b[1], b[2], s[0], s[1], s[2]
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cuda_13_uses_cusparse_12_abi() {
        let expected = if cfg!(windows) {
            ["cublas64_13.dll", "cusparse64_12.dll"]
        } else {
            ["libcublas.so.13", "libcusparse.so.12"]
        };
        assert_eq!(krylov_library_names(13), expected);
    }
}

pub(super) struct Api {
    pub cuda: Runtime,
    pub dss: Solver,
    version: [i32; 3],
}

impl Api {
    pub fn get() -> Result<&'static Api, &'static str> {
        static API: OnceLock<Result<Api, String>> = OnceLock::new();
        API.get_or_init(Self::load).as_ref().map_err(String::as_str)
    }

    fn load() -> Result<Api, String> {
        // The cudss C library comes in CUDA-major-specific distributions. Select
        // the matching CUDA runtime; the wheel's cudss SONAME itself lacks it.
        let (runtimes, library): (&[&str], &str) = if cfg!(target_os = "linux") {
            (&["libcudart.so.12", "libcudart.so.13"], "libcudss.so.1")
        } else if cfg!(windows) {
            (&["cudart64_12.dll", "cudart64_13.dll"], "cudss64_1.dll")
        } else {
            return Err("cuDSS is supported on Linux and Windows".into());
        };
        let dss = if let Some(path) = std::env::var_os("DATUM_CUDSS_LIBRARY") {
            Solver::open(&path)?
        } else {
            Solver::open(library.as_ref()).or_else(|system_error| {
                let root = std::env::var_os("XDG_DATA_HOME")
                    .filter(|p| !p.is_empty())
                    .map(PathBuf::from)
                    .or_else(|| {
                        std::env::var_os("HOME").map(|p| PathBuf::from(p).join(".local/share"))
                    });
                let Some(root) = root.filter(|_| cfg!(target_os = "linux")) else {
                    return Err(system_error);
                };
                let path = root.join("datum/cuda/nvidia/cu12/lib").join(library);
                Solver::open(path.as_os_str()).map_err(|detail| format!("{system_error}; {detail}"))
            })?
        };
        let mut version = [0; 3];
        for (i, v) in version.iter_mut().enumerate() {
            check(
                unsafe { (dss.cudssGetProperty)(i as i32, v) },
                "cudssGetProperty",
            )?;
        }
        if version[0] != 1 {
            return Err(format!(
                "expected cuDSS major version 1, found {}",
                version[0]
            ));
        }
        let paths = std::env::var_os("DATUM_CUDART_LIBRARY").map_or_else(
            || runtimes.iter().map(OsString::from).collect(),
            |path| vec![path],
        );
        let mut errors = Vec::new();
        for path in paths {
            match Runtime::open(&path) {
                Ok(cuda) => return Ok(Api { cuda, dss, version }),
                Err(e) => errors.push(e),
            }
        }
        Err(errors.join(", "))
    }

    pub fn device(&self) -> Result<i32, String> {
        let mut device = 0;
        check(
            unsafe { (self.cuda.cudaGetDevice)(&mut device) },
            "cudaGetDevice",
        )?;
        Ok(device)
    }

    pub fn identity(&self) -> Result<String, String> {
        let device = self.device()?;
        let mut sm = 0;
        let mut major = 0;
        let mut minor = 0;
        let mut driver = 0;
        let mut runtime = 0;
        for (attribute, value) in [(16, &mut sm), (75, &mut major), (76, &mut minor)] {
            check(
                unsafe { (self.cuda.cudaDeviceGetAttribute)(value, attribute, device) },
                "cudaDeviceGetAttribute",
            )?;
        }
        check(
            unsafe { (self.cuda.cudaDriverGetVersion)(&mut driver) },
            "cudaDriverGetVersion",
        )?;
        check(
            unsafe { (self.cuda.cudaRuntimeGetVersion)(&mut runtime) },
            "cudaRuntimeGetVersion",
        )?;
        let krylov = KrylovApi::get(self)
            .and_then(|k| k.identity())
            .unwrap_or_else(|_| "direct-only".into());
        Ok(format!(
            "cudss-{}.{}.{}-cuda{runtime}-driver{driver}-sm{major}{minor}x{sm}-device{device}-{krylov}",
            self.version[0], self.version[1], self.version[2]
        ))
    }
}
