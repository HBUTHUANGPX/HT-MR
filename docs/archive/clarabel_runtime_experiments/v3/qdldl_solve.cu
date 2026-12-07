// SPDX-License-Identifier: Apache-2.0
// CUDA adaptation of Clarabel 0.11.1 (Clarabel contributors), especially
// src/qdldl/qdldl.rs and src/algebra/csc/matrix_math.rs.
// The upstream license is retained in native/reference/Clarabel-LICENSE.md.
// One thread per independent system to retain Clarabel 0.11.1 loop order.
// Job descriptor indices correspond to qdldl_probe.cpp. Numeric operations are
// explicit round-to-nearest even when the build changes contraction defaults.
using Word = unsigned long long;

__device__ void solve(const Word *p, const Word *rows, const double *values,
                      const Word *perm, const double *dinv, const double *rhs,
                      double *x, double *work, Word n) {
  for (Word i = 0; i < n; ++i)
    work[i] = rhs[perm[i]];
  for (Word i = 0; i < n; ++i) {
    const auto xi = work[i];
    for (Word j = p[i]; j < p[i + 1]; ++j)
      work[rows[j]] = __dsub_rn(work[rows[j]], __dmul_rn(values[j], xi));
  }
  for (Word i = n; i-- > 0;) {
    double sum = 0.;
    for (Word j = p[i]; j < p[i + 1]; ++j)
      sum = __dadd_rn(sum, __dmul_rn(values[j], work[rows[j]]));
    work[i] = __dsub_rn(__dmul_rn(work[i], dinv[i]), sum);
  }
  for (Word i = 0; i < n; ++i)
    x[perm[i]] = work[i];
}

__device__ void residual(const Word *p, const Word *rows, const double *values,
                         const double *x, const double *rhs, double *out, Word n) {
  for (Word i = 0; i < n; ++i)
    out[i] = rhs[i];
  for (Word j = 0; j < n; ++j) {
    const auto xj = x[j];
    for (Word k = p[j]; k < p[j + 1]; ++k) {
      const auto i = rows[k];
      const auto a = -values[k];
      out[i] = __dadd_rn(out[i], __dmul_rn(a, xj));
      if (i != j)
        out[j] = __dadd_rn(out[j], __dmul_rn(a, x[i]));
    }
  }
}

// Numerical factorization follows Clarabel 0.11.1's QDLDL traversal.
// Symbolic ordering, elimination tree, Lnz and regularization settings are CPU inputs.
__device__ void factor(Word *data, Word *output, const Word *job) {
  const Word n = job[1], lnnz = job[10];
  const auto *ap = data + job[2], *ai = data + job[3];
  auto *f = reinterpret_cast<double *>(data);
  const auto *ax = f + job[4];
  const auto *lnz = data + job[5], *tree = data + job[6];
  const auto *sign = f + job[7];
  auto *metadata = output + job[8];
  auto *lp = metadata + 3;
  auto *li = lp + n + 1;
  auto *lx = reinterpret_cast<double *>(li + lnnz);
  auto *d = lx + lnnz;
  auto *dinv = d + n;
  auto *marked = data + job[9];
  auto *yidx = marked + n;
  auto *elimination = yidx + n;
  auto *next = elimination + n;
  auto *y = reinterpret_cast<double *>(next + n);
  const auto unknown = ~Word{0};
  const bool regularize = job[11];
  const auto eps = __longlong_as_double(job[12]);
  const auto delta = __longlong_as_double(job[13]);
  metadata[0] = 1;
  metadata[1] = 0;
  metadata[2] = 0;
  lp[0] = 0;
  for (Word k = 0; k < n; ++k) {
    lp[k + 1] = lp[k] + lnz[k];
    next[k] = lp[k];
    marked[k] = 0;
    y[k] = 0.;
    d[k] = 0.;
  }
  d[0] = ax[0];
  for (Word k = 0; k < n; ++k) {
    Word ny = 0;
    if (k != 0) {
      for (Word j = ap[k]; j < ap[k + 1]; ++j) {
        const auto row = ai[j];
        if (row == k) {
          d[k] = ax[j];
          continue;
        }
        y[row] = ax[j];
        if (marked[row])
          continue;
        marked[row] = 1;
        elimination[0] = row;
        Word ne = 1;
        for (Word e = tree[row]; e != unknown && e < k && !marked[e]; e = tree[e]) {
          marked[e] = 1;
          elimination[ne++] = e;
        }
        while (ne)
          yidx[ny++] = elimination[--ne];
      }
      while (ny) {
        const auto col = yidx[--ny];
        const auto slot = next[col];
        const auto yc = y[col];
        for (Word j = lp[col]; j < slot; ++j)
          y[li[j]] = __dsub_rn(y[li[j]], __dmul_rn(lx[j], yc));
        lx[slot] = __dmul_rn(yc, dinv[col]);
        d[k] = __dsub_rn(d[k], __dmul_rn(yc, lx[slot]));
        li[slot] = k;
        ++next[col];
        y[col] = 0.;
        marked[col] = 0;
      }
    }
    if (regularize && __dmul_rn(d[k], sign[k]) < eps) {
      d[k] = __dmul_rn(delta, sign[k]);
      ++metadata[2];
    }
    if (d[k] == 0.) {
      for (Word i = 3; i < 4 + 3 * n + 2 * lnnz; ++i)
        metadata[i] = 0;
      return;
    }
    metadata[1] += d[k] > 0.;
    dinv[k] = __ddiv_rn(1., d[k]);
  }
  metadata[0] = 0;
}

extern "C" __global__ void qdldl_probe_v3(Word *data, const Word *jobs, Word *output, Word count) {
  const auto i = static_cast<Word>(blockIdx.x) * blockDim.x + threadIdx.x;
  if (i >= count)
    return;
  const auto *job = jobs + 14 * i;
  auto *f = reinterpret_cast<double *>(data);
  auto *out = reinterpret_cast<double *>(output) + job[8];
  if (job[0] == 0) {
    const auto *indices = job[13] ? reinterpret_cast<const Word *>(job[13]) : data;
    const auto *values = reinterpret_cast<const double *>(indices);
    solve(indices + job[2], indices + job[3], values + job[4], indices + job[5],
          values + job[6], f + job[7], out, f + job[9], job[1]);
  } else if (job[0] == 1) {
    residual(data + job[2], data + job[3], f + job[4], f + job[6],
             f + job[7], out, job[1]);
  } else {
    factor(data, output, job);
  }
}
