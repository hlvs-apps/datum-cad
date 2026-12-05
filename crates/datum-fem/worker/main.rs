//! Isolated Gmsh C API worker. The parent owns timeouts and the working directory.
use std::ffi::{c_char, c_int, c_void, CStr, OsStr};
use std::ptr;

#[cfg(unix)]
fn load(path: &OsStr) -> Result<*mut c_void, String> {
    use std::ffi::CString;
    use std::os::unix::ffi::OsStrExt;

    #[cfg_attr(not(target_os = "macos"), link(name = "dl"))]
    extern "C" {
        fn dlopen(name: *const c_char, flags: c_int) -> *mut c_void;
        fn dlerror() -> *const c_char;
    }

    let path = CString::new(path.as_bytes()).map_err(|e| e.to_string())?;
    // RTLD_NOW resolves dependencies here, while RTLD_LOCAL keeps symbols private.
    let handle = unsafe { dlopen(path.as_ptr(), 2) };
    if handle.is_null() {
        let detail = unsafe { dlerror() };
        return Err(if detail.is_null() {
            "dynamic loader did not report an error".into()
        } else {
            unsafe { CStr::from_ptr(detail) }
                .to_string_lossy()
                .into_owned()
        });
    }
    Ok(handle)
}

#[cfg(unix)]
fn symbol(handle: *mut c_void, name: &CStr) -> *mut c_void {
    #[cfg_attr(not(target_os = "macos"), link(name = "dl"))]
    extern "C" {
        fn dlsym(handle: *mut c_void, name: *const c_char) -> *mut c_void;
    }
    unsafe { dlsym(handle, name.as_ptr()) }
}

#[cfg(windows)]
fn load(path: &OsStr) -> Result<*mut c_void, String> {
    use std::os::windows::ffi::OsStrExt;
    use std::path::Path;

    #[link(name = "kernel32")]
    extern "system" {
        fn LoadLibraryExW(path: *const u16, reserved: *mut c_void, flags: u32) -> *mut c_void;
        fn AddDllDirectory(path: *const u16) -> *mut c_void;
        fn RemoveDllDirectory(cookie: *mut c_void) -> i32;
    }

    const SEARCH_USER_DIRS: u32 = 0x0400;
    const SEARCH_SYSTEM32: u32 = 0x0800;
    const SEARCH_DLL_LOAD_DIR: u32 = 0x0100;
    // The app directory contains only the extracted worker, never an installed
    // Gmsh library. Leave it out of automatic and dependent DLL searches.
    const SEARCH_INSTALLED_DIRS: u32 = SEARCH_SYSTEM32 | SEARCH_USER_DIRS;
    let load = |path: &Path, flags| {
        let wide: Vec<u16> = path.as_os_str().encode_wide().chain([0]).collect();
        let handle = unsafe { LoadLibraryExW(wide.as_ptr(), ptr::null_mut(), flags) };
        if handle.is_null() {
            Err(std::io::Error::last_os_error().to_string())
        } else {
            Ok(handle)
        }
    };
    let path = Path::new(path);
    let bare = path.file_name() == Some(path.as_os_str());
    if !bare && !path.is_absolute() {
        return Err("Gmsh library path must be absolute".into());
    }
    let initial_flags = SEARCH_INSTALLED_DIRS | if bare { 0 } else { SEARCH_DLL_LOAD_DIR };
    if let Ok(handle) = load(path, initial_flags) {
        return Ok(handle);
    }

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
            .map(|dir| dir.join(path))
            .find(|p| p.is_file())
    } else {
        None
    };
    let installed = from_path.as_deref().unwrap_or(path);
    let flags = SEARCH_INSTALLED_DIRS
        | if installed.is_absolute() {
            SEARCH_DLL_LOAD_DIR
        } else {
            0
        };
    let cookies: Vec<_> = path_dirs
        .iter()
        .filter_map(|dir| {
            let wide: Vec<u16> = dir.as_os_str().encode_wide().chain([0]).collect();
            let cookie = unsafe { AddDllDirectory(wide.as_ptr()) };
            (!cookie.is_null()).then_some(cookie)
        })
        .collect();
    let result = load(installed, flags);
    for cookie in cookies {
        unsafe { RemoveDllDirectory(cookie) };
    }
    result
}

#[cfg(windows)]
fn symbol(handle: *mut c_void, name: &CStr) -> *mut c_void {
    #[link(name = "kernel32")]
    extern "system" {
        fn GetProcAddress(handle: *mut c_void, name: *const c_char) -> *mut c_void;
    }
    unsafe { GetProcAddress(handle, name.as_ptr()) }
}

fn run(handle: *mut c_void, probe: bool) -> Result<(), String> {
    // These are the C ABI declarations in Gmsh's gmshc.h (4.11 and newer).
    // Only the worker loads the native library. It exits after each job.
    macro_rules! function {
        ($name:ident, $ty:ty) => {{
            let address = symbol(
                handle,
                CStr::from_bytes_with_nul(concat!(stringify!($name), "\0").as_bytes())
                    .expect("symbol name"),
            );
            if address.is_null() {
                return Err(format!("missing Gmsh API symbol {}", stringify!($name)));
            }
            unsafe { std::mem::transmute::<*mut c_void, $ty>(address) }
        }};
    }
    let initialize = function!(
        gmshInitialize,
        unsafe extern "C" fn(c_int, *mut *mut c_char, c_int, c_int, *mut c_int)
    );
    let finalize = function!(gmshFinalize, unsafe extern "C" fn(*mut c_int));
    let open = function!(gmshOpen, unsafe extern "C" fn(*const c_char, *mut c_int));
    let get_string = function!(
        gmshOptionGetString,
        unsafe extern "C" fn(*const c_char, *mut *mut c_char, *mut c_int)
    );
    let free = function!(gmshFree, unsafe extern "C" fn(*mut c_void));

    let mut error = 0;
    // No command-line parser, no user configuration files and no GUI loop.
    unsafe { initialize(0, ptr::null_mut(), 0, 0, &mut error) };
    if error != 0 {
        return Err("Gmsh initialization failed".into());
    }
    if probe {
        let mut version = ptr::null_mut();
        unsafe { get_string(c"General.Version".as_ptr(), &mut version, &mut error) };
        if error != 0 || version.is_null() {
            return Err("could not read the Gmsh version".into());
        }
        let text = unsafe { CStr::from_ptr(version) }.to_string_lossy();
        println!("DATUM_GMSH_VERSION {text}");
        unsafe { free(version.cast()) };
    } else {
        // The script runs the same pinned meshing operations as the CLI.
        // On a volume/element-cap precheck it exits after emitting the marker.
        unsafe { open(c"driver.geo".as_ptr(), &mut error) };
        if error != 0 {
            return Err("Gmsh failed to execute the mesh driver".into());
        }
    }
    unsafe { finalize(&mut error) };
    if error != 0 {
        return Err("Gmsh finalization failed".into());
    }
    Ok(())
}

fn main() -> std::process::ExitCode {
    let args: Vec<_> = std::env::args_os().collect();
    let [_, action, library] = args.as_slice() else {
        return std::process::ExitCode::FAILURE;
    };
    let probe = action == "probe";
    if !probe && action != "mesh" {
        return std::process::ExitCode::FAILURE;
    }
    let handle = match load(library) {
        Ok(handle) => handle,
        Err(detail) => {
            eprintln!("{detail}");
            return std::process::ExitCode::from(2);
        }
    };
    match run(handle, probe) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(detail) => {
            eprintln!("Error: {detail}");
            std::process::ExitCode::FAILURE
        }
    }
}
