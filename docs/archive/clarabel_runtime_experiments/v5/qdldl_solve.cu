// SPDX-License-Identifier: Apache-2.0
// CUDA adaptation of Clarabel 0.11.1 (Clarabel contributors), especially
// src/qdldl/qdldl.rs and src/algebra/csc/matrix_math.rs.
// The upstream license is retained in native/reference/Clarabel-LICENSE.md.
// One block per independent system; ordered accumulation retains Clarabel loop order.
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

// Fused DirectLDL solve + original iterative refinement order.
// Input/output indexing is documented in refine_api.h and qdldl_probe.cpp.
__device__ Word bits(double x) { return static_cast<Word>(__double_as_longlong(x)); }
__device__ bool refine_finite(double x) { return (bits(x) & 0x7ff0000000000000ULL) != 0x7ff0000000000000ULL; }
__device__ double norm_inf(const double *x, Word n) {
  double result=0.;
  for (Word i=0;i<n;++i) {
    const Word a=bits(x[i]) & 0x7fffffffffffffffULL;
    if(a>0x7ff0000000000000ULL) return __longlong_as_double(0x7ff8000000000000ULL);
    const double value=__longlong_as_double(a);
    if(value>result) result=value;
  }
  return result;
}
__device__ void trace_state(Word *trace, Word &count, Word event, double error,
                            double ratio, const double *x,const double *e,const double *dx,Word n) {
  if(!trace) {++count;return;}
  auto *out=trace+count*(3+3*n);
  out[0]=event; out[1]=bits(error);out[2]=bits(ratio);
  for(Word i=0;i<n;++i) { out[3+i]=bits(x[i]);out[3+n+i]=bits(e[i]);out[3+2*n+i]=bits(dx[i]); }
  ++count;
}
__device__ void refine(Word *data, Word *output, const Word *job) {
  const Word n=job[1];auto *f=reinterpret_cast<double*>(data);
  const auto *indices=job[13]?reinterpret_cast<const Word*>(job[13]):data;
  const auto *values=reinterpret_cast<const double*>(indices);
  const auto *rhs=f+job[7];auto *work=f+job[9];
  auto *x=f+job[23], *e=f+job[17], *dx=f+job[18];
  auto *out=output+job[8];auto *trace=job[22]?out+3+3*n:nullptr;
  const auto *settings=f+job[19];
  Word count=0;bool success=true;
  solve(indices+job[2],indices+job[3],values+job[4],indices+job[5],values+job[6],rhs,x,work,n);
  trace_state(trace,count,0,0.,0.,x,e,dx,n);
  if(!job[21]) {
    for(Word i=0;i<n;++i) success=success&&refine_finite(x[i]);
  } else {
    const double normb=norm_inf(rhs,n);
    residual(data+job[14],data+job[15],f+job[16],x,rhs,e,n);
    double norme=norm_inf(e,n);
    trace_state(trace,count,1,norme,normb,x,e,dx,n);
    if(!refine_finite(norme)) success=false;
    else for(Word iteration=0;iteration<job[20];++iteration) {
      if(norme<=__dadd_rn(settings[1],__dmul_rn(settings[0],normb))) {
        trace_state(trace,count,2,norme,0.,x,e,dx,n);break;
      }
      const double last=norme;
      solve(indices+job[2],indices+job[3],values+job[4],indices+job[5],values+job[6],e,dx,work,n);
      for(Word i=0;i<n;++i) dx[i]=__dadd_rn(x[i],dx[i]);
      residual(data+job[14],data+job[15],f+job[16],dx,rhs,e,n);
      norme=norm_inf(e,n);
      if(!refine_finite(norme)) { success=false;trace_state(trace,count,3,norme,0.,x,e,dx,n);break; }
      const double ratio=__ddiv_rn(last,norme);
      if(ratio<settings[2]) {
        if(ratio>1.) {auto *tmp=x;x=dx;dx=tmp;}
        trace_state(trace,count,ratio>1.?4:5,norme,ratio,x,e,dx,n);break;
      }
      auto *tmp=x;x=dx;dx=tmp;
      trace_state(trace,count,6,norme,ratio,x,e,dx,n);
    }
  }
  out[0]=success;out[1]=count;out[2]=(x==f+job[18]);
  for(Word i=0;i<n;++i){out[3+i]=bits(x[i]);out[3+n+i]=bits(e[i]);out[3+2*n+i]=bits(dx[i]);}
}

// All 128 threads execute every synchronization point. Host validation proves
// strictly increasing L rows within each column and a bijective permutation.
// Each scatter then has exactly one writer per destination at that step.
struct CooperativeState {
  double rhs[512], work[512], first[512], error[512], second[512], products[512];
  double *x, *dx;
  double normb, norme, last;
  Word count;
  bool success, stop;
};

__device__ void solve_cooperative(const Word *p, const Word *rows,
    const double *values, const Word *perm, const double *dinv,
    const double *rhs, double *x, double *work, double *products, Word n) {
  for(Word i=threadIdx.x;i<n;i+=blockDim.x) work[i]=rhs[perm[i]];
  __syncthreads();
  for(Word i=0;i<n;++i) {
    const double xi=work[i];
    for(Word j=p[i]+threadIdx.x;j<p[i+1];j+=blockDim.x)
      work[rows[j]]=__dsub_rn(work[rows[j]],__dmul_rn(values[j],xi));
    __syncthreads();
  }
  for(Word i=n;i-- >0;) {
    for(Word j=p[i]+threadIdx.x;j<p[i+1];j+=blockDim.x)
      products[j-p[i]]=__dmul_rn(values[j],work[rows[j]]);
    __syncthreads();
    if(threadIdx.x==0) {
      double sum=0.;
      for(Word j=0;j<p[i+1]-p[i];++j) sum=__dadd_rn(sum,products[j]);
      work[i]=__dsub_rn(__dmul_rn(work[i],dinv[i]),sum);
    }
    __syncthreads();
  }
  for(Word i=threadIdx.x;i<n;i+=blockDim.x) x[perm[i]]=work[i];
  __syncthreads();
}

__device__ void refine_cooperative(Word *data,Word *output,const Word *job,
                                   CooperativeState &s) {
  const Word n=job[1]; auto *f=reinterpret_cast<double*>(data);
  const auto *indices=job[13]?reinterpret_cast<const Word*>(job[13]):data;
  const auto *values=reinterpret_cast<const double*>(indices);
  auto *out=output+job[8];auto *trace=job[22]?out+3+3*n:nullptr;
  const auto *settings=f+job[19];
  if(threadIdx.x==0) {
    s.x=s.first;s.dx=s.second;s.count=0;s.success=true;s.stop=false;
  }
  for(Word i=threadIdx.x;i<n;i+=blockDim.x) {
    s.rhs[i]=f[job[7]+i];s.error[i]=f[job[17]+i];s.second[i]=f[job[18]+i];
  }
  __syncthreads();
  solve_cooperative(indices+job[2],indices+job[3],values+job[4],indices+job[5],
                    values+job[6],s.rhs,s.x,s.work,s.products,n);
  if(threadIdx.x==0) {
    trace_state(trace,s.count,0,0.,0.,s.x,s.error,s.dx,n);
    if(!job[21]) {
      for(Word i=0;i<n;++i) s.success=s.success&&refine_finite(s.x[i]);
      s.stop=true;
    } else {
      s.normb=norm_inf(s.rhs,n);
      residual(data+job[14],data+job[15],f+job[16],s.x,s.rhs,s.error,n);
      s.norme=norm_inf(s.error,n);
      trace_state(trace,s.count,1,s.norme,s.normb,s.x,s.error,s.dx,n);
      if(!refine_finite(s.norme)) {s.success=false;s.stop=true;}
    }
  }
  __syncthreads();
  for(Word iteration=0;iteration<job[20];++iteration) {
    if(s.stop) break;
    // All warps must read the previous decision before thread zero can change it.
    __syncthreads();
    if(threadIdx.x==0) {
      if(s.norme<=__dadd_rn(settings[1],__dmul_rn(settings[0],s.normb))) {
        trace_state(trace,s.count,2,s.norme,0.,s.x,s.error,s.dx,n);s.stop=true;
      } else s.last=s.norme;
    }
    __syncthreads();
    if(s.stop) break;
    solve_cooperative(indices+job[2],indices+job[3],values+job[4],indices+job[5],
                      values+job[6],s.error,s.dx,s.work,s.products,n);
    for(Word i=threadIdx.x;i<n;i+=blockDim.x) s.dx[i]=__dadd_rn(s.x[i],s.dx[i]);
    __syncthreads();
    if(threadIdx.x==0) {
      residual(data+job[14],data+job[15],f+job[16],s.dx,s.rhs,s.error,n);
      s.norme=norm_inf(s.error,n);
      if(!refine_finite(s.norme)) {
        s.success=false;s.stop=true;
        trace_state(trace,s.count,3,s.norme,0.,s.x,s.error,s.dx,n);
      } else {
        const double ratio=__ddiv_rn(s.last,s.norme);
        if(ratio<settings[2]) {
          if(ratio>1.) {auto *tmp=s.x;s.x=s.dx;s.dx=tmp;}
          trace_state(trace,s.count,ratio>1.?4:5,s.norme,ratio,s.x,s.error,s.dx,n);
          s.stop=true;
        } else {
          auto *tmp=s.x;s.x=s.dx;s.dx=tmp;
          trace_state(trace,s.count,6,s.norme,ratio,s.x,s.error,s.dx,n);
        }
      }
    }
    __syncthreads();
  }
  if(threadIdx.x==0) {out[0]=s.success;out[1]=s.count;out[2]=(s.x==s.second);}
  for(Word i=threadIdx.x;i<n;i+=blockDim.x) {
    out[3+i]=bits(s.x[i]);out[3+n+i]=bits(s.error[i]);out[3+2*n+i]=bits(s.dx[i]);
  }
}

extern "C" __global__ void qdldl_probe_v5(Word *data,const Word *jobs,Word *output,Word count) {
  const Word i=blockIdx.x;
  if(i>=count)return;
  const auto *job=jobs+24*i;
  __shared__ CooperativeState shared;
  if(job[0]==3) {
    if(job[1]>512)return; // Host rejects this before submission; never fallback.
    refine_cooperative(data,output,job,shared);
  } else if(threadIdx.x==0) {
    auto *f=reinterpret_cast<double*>(data);
    auto *out=reinterpret_cast<double*>(output)+job[8];
    if(job[0]==0) {
      const auto *indices=job[13]?reinterpret_cast<const Word*>(job[13]):data;
      const auto *values=reinterpret_cast<const double*>(indices);
      solve(indices+job[2],indices+job[3],values+job[4],indices+job[5],
            values+job[6],f+job[7],out,f+job[9],job[1]);
    } else if(job[0]==1)
      residual(data+job[2],data+job[3],f+job[4],f+job[6],f+job[7],out,job[1]);
    else factor(data,output,job);
  }
}

