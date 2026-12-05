//! A worker keeps its last sparse pattern and numerical factor. Replacing a
//! plan frees its descriptors, factor and device buffers before allocating the
//! next one, so two refinement levels do not occupy GPU memory together.
use crate::ffi::{check, Api, Handle};
use std::mem::{size_of, size_of_val};
use std::ptr::{null, null_mut};

const ANALYSIS: i32 = 3;
const FACTORIZATION: i32 = 4;
const REFACTORIZATION: i32 = 8;
const SOLVE: i32 = 0x3f0;
const F64: i32 = 1;
const I32: i32 = 10;
const SPD: i32 = 3;
const UPPER: i32 = 2;
const ZERO_BASE: i32 = 0;
const COLUMN_MAJOR: i32 = 0;

pub(super) struct Upper {
    offsets: Vec<i32>,
    columns: Vec<i32>,
    values: Vec<f64>,
}

impl Upper {
    pub fn from_csr(ptr: &[usize], col: &[usize], val: &[f64], n: usize) -> Result<Self, String> {
        if n == 0
            || n >= i32::MAX as usize
            || ptr.len() != n + 1
            || col.len() != val.len()
            || ptr.first() != Some(&0)
            || ptr.last() != Some(&col.len())
            || ptr.windows(2).any(|p| p[0] > p[1])
        {
            return Err("invalid or oversized stiffness matrix dimensions".into());
        }
        let mut offsets = Vec::with_capacity(n + 1);
        let mut columns = Vec::with_capacity((col.len() + n) / 2);
        let mut values = Vec::with_capacity(columns.capacity());
        offsets.push(0);
        for row in 0..n {
            let begin = ptr[row];
            let end = ptr[row + 1];
            let indices = &col[begin..end];
            if indices.windows(2).any(|c| c[0] >= c[1]) || indices.last().is_some_and(|&j| j >= n) {
                return Err(format!(
                    "invalid sorted stiffness matrix indices in row {row}"
                ));
            }
            let diagonal = indices
                .binary_search(&row)
                .map_err(|_| format!("stiffness matrix is missing diagonal {row}"))?;
            for &j in &indices[diagonal..] {
                columns.push(j as i32);
            }
            values.extend_from_slice(&val[begin + diagonal..end]);
            offsets.push(
                i32::try_from(columns.len()).map_err(|_| "too many stiffness matrix entries")?,
            );
        }
        if values.iter().any(|v| !v.is_finite()) {
            return Err("nonfinite stiffness entry".into());
        }
        Ok(Self {
            offsets,
            columns,
            values,
        })
    }
}

pub(super) struct Context {
    pub device: i32,
    api: &'static Api,
    handle: Handle,
    config: Handle,
    stream: Handle,
    plan: Option<Plan>,
}

impl Context {
    pub fn new(api: &'static Api) -> Result<Self, String> {
        let d = &api.dss;
        let mut ctx = Self {
            api,
            device: api.device()?,
            handle: null_mut(),
            config: null_mut(),
            stream: null_mut(),
            plan: None,
        };
        check(
            unsafe { (api.cuda.cudaStreamCreateWithFlags)(&mut ctx.stream, 0) },
            "cudaStreamCreateWithFlags",
        )?;
        check(unsafe { (d.cudssCreate)(&mut ctx.handle) }, "cudssCreate")?;
        check(
            unsafe { (d.cudssSetStream)(ctx.handle, ctx.stream) },
            "cudssSetStream",
        )?;
        check(
            unsafe { (d.cudssConfigCreate)(&mut ctx.config) },
            "cudssConfigCreate",
        )?;
        let enabled = 1i32;
        // CUDSS_CONFIG_DETERMINISTIC_MODE, cuDSS 1.x ABI.
        check(
            unsafe {
                (d.cudssConfigSet)(
                    ctx.config,
                    24,
                    (&enabled as *const i32).cast(),
                    size_of_val(&enabled),
                )
            },
            "cudssConfigSet(deterministic)",
        )?;
        Ok(ctx)
    }

    pub fn solve(&mut self, a: Upper, rhs: &mut [f64], limit: usize) -> Result<Solved, String> {
        if rhs.iter().any(|r| !r.is_finite()) {
            return Err("nonfinite force vector".into());
        }
        let (p, solved) = self.factor(a, limit)?;
        p.upload(p.rhs_d, rhs)?;
        p.execute(SOLVE)?;
        let bytes = size_of_val(rhs);
        // Keep the caller's right-hand side intact if a transfer or GPU solve fails.
        check(
            unsafe {
                (p.api.cuda.cudaMemcpyAsync)(
                    p.solution.as_mut_ptr().cast(),
                    p.solution_d,
                    bytes,
                    2,
                    p.stream,
                )
            },
            "cudaMemcpyAsync(solution)",
        )?;
        p.synchronize()?;
        if p.solution.iter().any(|v| !v.is_finite()) {
            return Err("cuDSS returned a nonfinite displacement".into());
        }
        rhs.copy_from_slice(&p.solution);
        Ok(solved)
    }

    pub fn factor(&mut self, mut a: Upper, limit: usize) -> Result<(&mut Plan, Solved), String> {
        let same = self
            .plan
            .as_ref()
            .is_some_and(|p| p.offsets == a.offsets && p.columns == a.columns);
        if !same {
            self.plan.take();
            self.plan = Some(Plan::new(self, &mut a)?);
        }
        // The plan owns the sparse pattern; release any temporary pattern
        // before refactorizing a large contact tangent.
        drop(a.offsets);
        drop(a.columns);
        let p = self.plan.as_mut().expect("initialized above");
        if p.entries > limit {
            return Err(format!(
                "cuDSS needs {} factor entries, limit {limit}",
                p.entries
            ));
        }
        let factorized = p.last_values != a.values;
        if factorized {
            // The first analysis already uploaded its matrix values.
            if same {
                p.upload(p.values_d, &a.values)?;
            }
            p.execute(if p.last_values.is_empty() {
                FACTORIZATION
            } else {
                REFACTORIZATION
            })?;
            p.synchronize()?;
            let info: i32 = p.query(0)?;
            if info != 0 {
                return Err(format!(
                    "cuDSS stiffness factorization failed at pivot {info}"
                ));
            }
            p.last_values = a.values;
        }
        let solved = Solved {
            entries: p.entries,
            analyzed: !same,
            factorized,
        };
        Ok((p, solved))
    }
}

pub(super) struct Solved {
    pub entries: usize,
    pub analyzed: bool,
    pub factorized: bool,
}

impl Drop for Context {
    fn drop(&mut self) {
        // CUDA's current device is per host thread. An embedding application
        // may have switched it since this context was last used.
        let previous = self.api.device().ok();
        if previous != Some(self.device) {
            unsafe {
                (self.api.cuda.cudaSetDevice)(self.device);
            }
        }
        self.plan.take();
        unsafe {
            if !self.config.is_null() {
                (self.api.dss.cudssConfigDestroy)(self.config);
            }
            if !self.handle.is_null() {
                (self.api.dss.cudssDestroy)(self.handle);
            }
            if !self.stream.is_null() {
                (self.api.cuda.cudaStreamDestroy)(self.stream);
            }
            if let Some(device) = previous.filter(|d| *d != self.device) {
                (self.api.cuda.cudaSetDevice)(device);
            }
        }
    }
}

pub(super) struct Plan {
    api: &'static Api,
    handle: Handle,
    config: Handle,
    stream: Handle,
    data: Handle,
    matrix: Handle,
    b: Handle,
    x: Handle,
    offsets_d: Handle,
    columns_d: Handle,
    values_d: Handle,
    rhs_d: Handle,
    solution_d: Handle,
    offsets: Vec<i32>,
    columns: Vec<i32>,
    last_values: Vec<f64>,
    solution: Vec<f64>,
    entries: usize,
}

impl Plan {
    fn new(ctx: &Context, a: &mut Upper) -> Result<Self, String> {
        let n = (a.offsets.len() - 1) as i64;
        let nnz = a.columns.len() as i64;
        let mut p = Self {
            api: ctx.api,
            handle: ctx.handle,
            config: ctx.config,
            stream: ctx.stream,
            data: null_mut(),
            matrix: null_mut(),
            b: null_mut(),
            x: null_mut(),
            offsets_d: null_mut(),
            columns_d: null_mut(),
            values_d: null_mut(),
            rhs_d: null_mut(),
            solution_d: null_mut(),
            offsets: Vec::new(),
            columns: Vec::new(),
            last_values: Vec::new(),
            solution: vec![0.0; n as usize],
            entries: 0,
        };
        let alloc = |buffer, bytes| {
            check(
                unsafe { (ctx.api.cuda.cudaMalloc)(buffer, bytes) },
                "cudaMalloc",
            )
        };
        alloc(&mut p.offsets_d, size_of_val(a.offsets.as_slice()))?;
        alloc(&mut p.columns_d, size_of_val(a.columns.as_slice()))?;
        alloc(&mut p.values_d, size_of_val(a.values.as_slice()))?;
        alloc(&mut p.rhs_d, size_of_val(p.solution.as_slice()))?;
        alloc(&mut p.solution_d, size_of_val(p.solution.as_slice()))?;
        p.upload(p.offsets_d, &a.offsets)?;
        p.upload(p.columns_d, &a.columns)?;
        p.upload(p.values_d, &a.values)?;
        let d = &ctx.api.dss;
        check(
            unsafe { (d.cudssDataCreate)(ctx.handle, &mut p.data) },
            "cudssDataCreate",
        )?;
        check(
            unsafe {
                (d.cudssMatrixCreateCsr)(
                    &mut p.matrix,
                    n,
                    n,
                    nnz,
                    p.offsets_d,
                    null(),
                    p.columns_d,
                    p.values_d,
                    I32,
                    I32,
                    F64,
                    SPD,
                    UPPER,
                    ZERO_BASE,
                )
            },
            "cudssMatrixCreateCsr",
        )?;
        check(
            unsafe { (d.cudssMatrixCreateDn)(&mut p.b, n, 1, n, p.rhs_d, F64, COLUMN_MAJOR) },
            "cudssMatrixCreateDn(rhs)",
        )?;
        check(
            unsafe { (d.cudssMatrixCreateDn)(&mut p.x, n, 1, n, p.solution_d, F64, COLUMN_MAJOR) },
            "cudssMatrixCreateDn(solution)",
        )?;
        p.execute(ANALYSIS)?;
        p.synchronize()?;
        let entries: i64 = p.query(1)?; // CUDSS_DATA_LU_NNZ after symbolic analysis.
        p.entries = usize::try_from(entries).map_err(|_| "invalid cuDSS factor size")?;
        p.offsets = std::mem::take(&mut a.offsets);
        p.columns = std::mem::take(&mut a.columns);
        Ok(p)
    }

    fn upload<T>(&self, device: Handle, values: &[T]) -> Result<(), String> {
        check(
            unsafe {
                (self.api.cuda.cudaMemcpy)(device, values.as_ptr().cast(), size_of_val(values), 1)
            },
            "cudaMemcpy(host to device)",
        )
    }

    pub fn device_solve(&self) -> Result<(), String> {
        self.execute(SOLVE)
    }
    pub fn device_rhs(&self) -> Handle {
        self.rhs_d
    }
    pub fn device_solution(&self) -> Handle {
        self.solution_d
    }
    pub fn stream(&self) -> Handle {
        self.stream
    }

    fn execute(&self, phase: i32) -> Result<(), String> {
        check(
            unsafe {
                (self.api.dss.cudssExecute)(
                    self.handle,
                    phase,
                    self.config,
                    self.data,
                    self.matrix,
                    self.x,
                    self.b,
                )
            },
            "cudssExecute",
        )
    }

    fn synchronize(&self) -> Result<(), String> {
        check(
            unsafe { (self.api.cuda.cudaStreamSynchronize)(self.stream) },
            "cudaStreamSynchronize",
        )
    }

    fn query<T: Default>(&self, key: i32) -> Result<T, String> {
        let mut value = T::default();
        let mut bytes = 0;
        check(
            unsafe {
                (self.api.dss.cudssDataGet)(
                    self.handle,
                    self.data,
                    key,
                    (&mut value as *mut T).cast(),
                    size_of::<T>(),
                    &mut bytes,
                )
            },
            "cudssDataGet",
        )?;
        if bytes != size_of::<T>() {
            return Err(format!("unexpected cuDSS data size {bytes} for key {key}"));
        }
        Ok(value)
    }
}

impl Drop for Plan {
    fn drop(&mut self) {
        // A failed asynchronous operation may still have work queued. All
        // backing storage, including the host solution, outlives that work.
        let _ = self.synchronize();
        unsafe {
            for matrix in [self.matrix, self.b, self.x] {
                if !matrix.is_null() {
                    (self.api.dss.cudssMatrixDestroy)(matrix);
                }
            }
            if !self.data.is_null() {
                (self.api.dss.cudssDataDestroy)(self.handle, self.data);
            }
            for ptr in [
                self.offsets_d,
                self.columns_d,
                self.values_d,
                self.rhs_d,
                self.solution_d,
            ] {
                if !ptr.is_null() {
                    (self.api.cuda.cudaFree)(ptr);
                }
            }
        }
    }
}
