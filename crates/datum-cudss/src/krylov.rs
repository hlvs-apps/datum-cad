//! Device allocations, dense vector arithmetic and deterministic CSR matvecs
//! used by the two-level solver. All operations share the cuDSS stream.
use crate::ffi::{check, Api, Handle, KrylovApi};
use std::mem::size_of_val;
use std::ptr::null_mut;

pub(super) struct Buffer {
    api: &'static Api,
    pub ptr: Handle,
}

impl Buffer {
    pub fn new(api: &'static Api, bytes: usize) -> Result<Self, String> {
        let mut ptr = null_mut();
        if bytes > 0 {
            check(
                unsafe { (api.cuda.cudaMalloc)(&mut ptr, bytes) },
                "cudaMalloc(Krylov)",
            )?;
        }
        Ok(Self { api, ptr })
    }

    pub fn upload<T>(api: &'static Api, data: &[T]) -> Result<Self, String> {
        let bytes = size_of_val(data);
        let b = Self::new(api, bytes)?;
        if bytes > 0 {
            check(
                unsafe { (api.cuda.cudaMemcpy)(b.ptr, data.as_ptr().cast(), bytes, 1) },
                "cudaMemcpy(Krylov input)",
            )?;
        }
        Ok(b)
    }
}

impl Drop for Buffer {
    fn drop(&mut self) {
        if !self.ptr.is_null() {
            unsafe {
                (self.api.cuda.cudaFree)(self.ptr);
            }
        }
    }
}

pub(super) struct Ops {
    pub api: &'static Api,
    libs: &'static KrylovApi,
    sparse: Handle,
    blas: Handle,
    pub stream: Handle,
}

impl Ops {
    pub fn new(api: &'static Api, stream: Handle) -> Result<Self, String> {
        let libs = KrylovApi::get(api)?;
        let mut ops = Self {
            api,
            libs,
            stream,
            sparse: null_mut(),
            blas: null_mut(),
        };
        check(
            unsafe { (libs.sparse.cusparseCreate)(&mut ops.sparse) },
            "cusparseCreate",
        )?;
        check(
            unsafe { (libs.sparse.cusparseSetStream)(ops.sparse, stream) },
            "cusparseSetStream",
        )?;
        check(
            unsafe { (libs.blas.cublasCreate_v2)(&mut ops.blas) },
            "cublasCreate",
        )?;
        check(
            unsafe { (libs.blas.cublasSetStream_v2)(ops.blas, stream) },
            "cublasSetStream",
        )?;
        Ok(ops)
    }

    pub fn dot(&self, n: i32, x: Handle, y: Handle) -> Result<f64, String> {
        let mut result = 0.;
        check(
            unsafe { (self.libs.blas.cublasDdot_v2)(self.blas, n, x, 1, y, 1, &mut result) },
            "cublasDdot",
        )?;
        Ok(result)
    }

    pub fn axpy(&self, n: i32, alpha: f64, x: Handle, y: Handle) -> Result<(), String> {
        check(
            unsafe { (self.libs.blas.cublasDaxpy_v2)(self.blas, n, &alpha, x, 1, y, 1) },
            "cublasDaxpy",
        )
    }

    pub fn scale(&self, n: i32, alpha: f64, x: Handle) -> Result<(), String> {
        check(
            unsafe { (self.libs.blas.cublasDscal_v2)(self.blas, n, &alpha, x, 1) },
            "cublasDscal",
        )
    }

    pub fn apply_diagonal(&self, n: i32, diag: Handle, r: Handle, z: Handle) -> Result<(), String> {
        // Left diagonal times an n-by-1 dense matrix.
        check(
            unsafe { (self.libs.blas.cublasDdgmm)(self.blas, 0, n, 1, r, n, diag, 1, z, n) },
            "cublasDdgmm",
        )
    }

    pub fn copy(&self, n: usize, src: Handle, dst: Handle) -> Result<(), String> {
        check(
            unsafe { (self.api.cuda.cudaMemcpyAsync)(dst, src, n * 8, 3, self.stream) },
            "cudaMemcpyAsync(vector)",
        )
    }
}

impl Drop for Ops {
    fn drop(&mut self) {
        unsafe {
            (self.api.cuda.cudaStreamSynchronize)(self.stream);
            if !self.blas.is_null() {
                (self.libs.blas.cublasDestroy_v2)(self.blas);
            }
            if !self.sparse.is_null() {
                (self.libs.sparse.cusparseDestroy)(self.sparse);
            }
        }
    }
}

pub(super) struct Operator<'a> {
    ops: &'a Ops,
    matrix: Handle,
    src: Handle,
    dst: Handle,
    // These buffers own the pointers borrowed by the cuSPARSE descriptor.
    _offsets: Buffer,
    _cols: Buffer,
    _values: Buffer,
    workspace: Buffer,
}

impl<'a> Operator<'a> {
    pub fn new(
        ops: &'a Ops,
        shape: (usize, usize),
        ptr: &[i32],
        idx: &[i32],
        val: &[f64],
        vectors: (Handle, Handle),
    ) -> Result<Self, String> {
        let (rows, cols) = shape;
        let (src, dst) = vectors;
        let mut op = Self {
            ops,
            matrix: null_mut(),
            src: null_mut(),
            dst: null_mut(),
            _offsets: Buffer::upload(ops.api, ptr)?,
            _cols: Buffer::upload(ops.api, idx)?,
            _values: Buffer::upload(ops.api, val)?,
            workspace: Buffer::new(ops.api, 0)?,
        };
        // CUDA_R_64F = 1, CUSPARSE_INDEX_32I = 2.
        let s = &ops.libs.sparse;
        check(
            unsafe {
                (s.cusparseCreateCsr)(
                    &mut op.matrix,
                    rows as i64,
                    cols as i64,
                    idx.len() as i64,
                    op._offsets.ptr,
                    op._cols.ptr,
                    op._values.ptr,
                    2,
                    2,
                    0,
                    1,
                )
            },
            "cusparseCreateCsr",
        )?;
        check(
            unsafe { (s.cusparseCreateDnVec)(&mut op.src, cols as i64, src, 1) },
            "cusparseCreateDnVec(input)",
        )?;
        check(
            unsafe { (s.cusparseCreateDnVec)(&mut op.dst, rows as i64, dst, 1) },
            "cusparseCreateDnVec(output)",
        )?;
        let mut bytes = 0;
        check(
            unsafe {
                (s.cusparseSpMV_bufferSize)(
                    ops.sparse, 0, &1., op.matrix, op.src, &0., op.dst, 1, 3, &mut bytes,
                )
            },
            "cusparseSpMV_bufferSize",
        )?;
        op.workspace = Buffer::new(ops.api, bytes)?;
        Ok(op)
    }

    pub fn apply(&self, alpha: f64, x: Handle, beta: f64, y: Handle) -> Result<(), String> {
        let s = &self.ops.libs.sparse;
        check(
            unsafe { (s.cusparseDnVecSetValues)(self.src, x) },
            "cusparseDnVecSetValues(input)",
        )?;
        check(
            unsafe { (s.cusparseDnVecSetValues)(self.dst, y) },
            "cusparseDnVecSetValues(output)",
        )?;
        // Explicit, non-transposed CSR_ALG2 provides deterministic SpMV.
        check(
            unsafe {
                (s.cusparseSpMV)(
                    self.ops.sparse,
                    0,
                    &alpha,
                    self.matrix,
                    self.src,
                    &beta,
                    self.dst,
                    1,
                    3,
                    self.workspace.ptr,
                )
            },
            "cusparseSpMV",
        )
    }
}

impl Drop for Operator<'_> {
    fn drop(&mut self) {
        let s = &self.ops.libs.sparse;
        unsafe {
            (self.ops.api.cuda.cudaStreamSynchronize)(self.ops.stream);
            if !self.dst.is_null() {
                (s.cusparseDestroyDnVec)(self.dst);
            }
            if !self.src.is_null() {
                (s.cusparseDestroyDnVec)(self.src);
            }
            if !self.matrix.is_null() {
                (s.cusparseDestroySpMat)(self.matrix);
            }
        }
    }
}
