#include "qdldl_callback.h"

#include <cuda.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <vector>

namespace {
using Word = unsigned long long;
using Job = std::array<Word, 14>;
static_assert(sizeof(Word) == sizeof(std::size_t) && sizeof(Word) == sizeof(double));
constexpr std::size_t batch_limit = 64;
constexpr std::size_t cache_slots = 32;
constexpr Word max_factor_words = 2 * 1024 * 1024 / sizeof(Word);
struct FactorSlot {
  Word generation = 0;
  Word last_batch = 0;
  Word capacity = 0;
  CUdeviceptr ptr = 0;
};
struct FactorUpload {
  std::size_t slot;
  Word offset;
  Word words;
};

void check(CUresult code, const char *operation) {
  if (code == CUDA_SUCCESS)
    return;
  const char *name = nullptr;
  cuGetErrorName(code, &name);
  std::fprintf(stderr, "%s: %s\n", operation, name ? name : "CUDA error");
  throw std::runtime_error(operation);
}

struct CurrentContext {
  explicit CurrentContext(CUcontext context) {
    check(cuCtxPushCurrent(context), "cuCtxPushCurrent");
  }
  ~CurrentContext() {
    CUcontext popped = nullptr;
    cuCtxPopCurrent(&popped);
  }
};

struct Probe {
  CUdevice device{};
  CUcontext context{};
  CUmodule module{};
  CUfunction kernel{};
  CUstream stream{};
  CUdeviceptr gpu{};
  void *host{};
  std::size_t capacity{};
  std::vector<Word> data;
  std::vector<Job> jobs;
  std::vector<Word> reference;
  std::array<Word, 3> count{}, elements{}, mismatches{};
  Word batches{};
  Word output_words{};
  std::array<FactorSlot, cache_slots> factors;
  std::vector<FactorUpload> uploads;
  Word factor_hits{}, factor_misses{}, factor_bypass{};

  void init(const char *cubin) {
    check(cuInit(0), "cuInit");
    check(cuDeviceGet(&device, 0), "cuDeviceGet");
    check(cuDevicePrimaryCtxRetain(&context, device), "cuDevicePrimaryCtxRetain");
    CurrentContext current(context);
    check(cuModuleLoad(&module, cubin), "cuModuleLoad");
    check(cuModuleGetFunction(&kernel, module, "qdldl_probe_v3"), "cuModuleGetFunction");
    check(cuStreamCreate(&stream, CU_STREAM_NON_BLOCKING), "cuStreamCreate");
  }

  ~Probe() {
    if (!context)
      return;
    if (cuCtxPushCurrent(context) == CUDA_SUCCESS) {
      if (stream) cuStreamSynchronize(stream);
      if (gpu) cuMemFree(gpu);
      for (const auto &slot : factors)
        if (slot.ptr) cuMemFree(slot.ptr);
      if (host) cuMemFreeHost(host);
      if (stream) cuStreamDestroy(stream);
      if (module) cuModuleUnload(module);
      CUcontext popped = nullptr;
      cuCtxPopCurrent(&popped);
    }
    cuDevicePrimaryCtxRelease(device);
  }

  Word append(const void *source, std::size_t size) {
    const Word offset = data.size();
    data.resize(offset + size);
    if (source && size)
      std::memcpy(data.data() + offset, source, size * sizeof(Word));
    return offset;
  }

  Word reserve_output(Word size) {
    const auto offset = output_words;
    output_words += size;
    return offset;
  }

  void expect(const void *source, std::size_t size) {
    if (!size)
      return;
    const auto begin = reference.size();
    reference.resize(begin + size);
    std::memcpy(reference.data() + begin, source, size * sizeof(Word));
  }

  std::span<const char> run(bool replace = false) {
    if (jobs.empty())
      return {};
    CurrentContext current(context);
    const auto data_size = data.size() * sizeof(Word);
    const auto descriptor_size = jobs.size() * sizeof(Job);
    const auto input_size = data_size + descriptor_size;
    const auto output_size = output_words * sizeof(Word);
    const auto bytes = input_size + output_size;
    if (bytes > capacity) {
      capacity = 0;
      if (gpu) {
        check(cuMemFree(gpu), "cuMemFree");
        gpu = 0;
      }
      if (host) {
        check(cuMemFreeHost(host), "cuMemFreeHost");
        host = nullptr;
      }
      check(cuMemAlloc(&gpu, bytes), "cuMemAlloc");
      check(cuMemAllocHost(&host, bytes), "cuMemAllocHost");
      capacity = bytes;
    }
    for (const auto &upload : uploads) {
      auto &slot = factors[upload.slot];
      if (slot.capacity < upload.words) {
        if (slot.ptr) {
          check(cuMemFree(slot.ptr), "cuMemFree cached factor");
          slot.ptr = 0;
        }
        check(cuMemAlloc(&slot.ptr, upload.words * sizeof(Word)), "cuMemAlloc cached factor");
        slot.capacity = upload.words;
      }
    }
    for (auto &job : jobs)
      if (job[0] == 0 && job[13])
        job[13] = factors[job[13] - 1].ptr;

    auto d_jobs = gpu + data_size;
    auto d_output = gpu + input_size;
    auto *h_output = static_cast<char *>(host) + input_size;
    std::memcpy(host, data.data(), data_size);
    std::memcpy(static_cast<char *>(host) + data_size, jobs.data(), descriptor_size);
    check(cuMemcpyHtoDAsync(gpu, host, input_size, stream), "cuMemcpyHtoDAsync");
    for (const auto &upload : uploads)
      check(cuMemcpyDtoDAsync(factors[upload.slot].ptr, gpu + upload.offset * sizeof(Word),
                             upload.words * sizeof(Word), stream),
            "cuMemcpyDtoDAsync cached factor");
    Word job_count = jobs.size();
    void *args[] = {&gpu, &d_jobs, &d_output, &job_count};
    check(cuLaunchKernel(kernel, 1, 1, 1, batch_limit, 1, 1, 0, stream, args, nullptr),
          "cuLaunchKernel");
    check(cuMemcpyDtoHAsync(h_output, d_output, output_size, stream), "cuMemcpyDtoHAsync");
    check(cuStreamSynchronize(stream), "cuStreamSynchronize");
    if (!replace) {
      const char *path = std::getenv("UMR_GPU_QDLDL_TRACE");
      const char *selected = std::getenv("UMR_GPU_QDLDL_TRACE_BATCH");
      const Word trace_batch = selected ? std::strtoull(selected, nullptr, 10) : 0;
      if (path && batches == trace_batch) {
        if (std::getenv("UMR_GPU_QDLDL_CACHE"))
          throw std::runtime_error("Use uncached replay for portable QDLDL traces");
        // Preserve one observed batch's inputs and both outputs for inspection.
        const Word sizes[]{jobs.size(), data.size(), reference.size(), output_words};
        std::ofstream trace(path, std::ios::binary);
        trace.write("UMRQDL02", 8);
        trace.write(reinterpret_cast<const char *>(sizes), sizeof(sizes));
        trace.write(reinterpret_cast<const char *>(jobs.data()), descriptor_size);
        trace.write(reinterpret_cast<const char *>(data.data()), data_size);
        trace.write(reinterpret_cast<const char *>(reference.data()),
                    reference.size() * sizeof(Word));
        trace.write(h_output, output_size);
        if (!trace)
          throw std::runtime_error("Cannot write QDLDL trace");
      }
    }
    ++batches;

    std::size_t compared = 0;
    for (const auto &job : jobs) {
      const auto kind = job[0];
      ++count[kind];
      const auto *output = h_output + job[8] * sizeof(Word);
      const auto n = job[1];
      const auto words = kind == 2 ? (4 + 3 * n + 2 * job[10]) : n;
      if (replace) {
        elements[kind] += words;
        continue;
      }
      // A failed factorization leaves partial factors that callers never use.
      const auto meaningful = kind == 2 && reference[compared] != 0 ? Word{1} : words;
      elements[kind] += meaningful;
      for (Word i = 0; i < meaningful; ++i) {
        const Word expected = reference[compared + i];
        Word actual;
        std::memcpy(&actual, output + i * sizeof(Word), sizeof(Word));
        if (expected != actual) {
          if (++mismatches[kind] == 1)
            std::fprintf(stderr, "QDLDL kind=%llu job=%llu element=%llu expected=%016llx gpu=%016llx\n",
                         kind, count[kind], i, expected, actual);
        }
      }
      compared += words;
    }
    jobs.clear();
    uploads.clear();
    data.clear();
    reference.clear();
    output_words = 0;
    // Borrowed pinned output remains valid until the next run or destruction.
    return {h_output, output_size};
  }

  bool use_cached_factor(Job &job, Word generation, Word n, Word nnz,
                         const std::size_t *columns, const std::size_t *rows,
                         const double *values, const std::size_t *perm, const double *dinv) {
    if (!generation)
      return false;
    const Word words = 3 * n + 1 + 2 * nnz;
    const Word current = batches + 1;
    std::size_t slot = factors.size();
    std::size_t oldest = factors.size();
    if (words <= max_factor_words) {
      for (std::size_t i = 0; i < factors.size(); ++i) {
        const auto &factor = factors[i];
        if (factor.generation == generation) {
          slot = i;
          break;
        }
        if (factor.last_batch != current &&
            (oldest == factors.size() || factor.last_batch < factors[oldest].last_batch))
          oldest = i;
      }
    }
    if (slot != factors.size()) {
      ++factor_hits;
    } else if (oldest != factors.size()) {
      ++factor_misses;
      slot = oldest;
      const auto offset = append(columns, n + 1);
      append(rows, nnz);
      append(values, nnz);
      append(perm, n);
      append(dinv, n);
      factors[slot].generation = generation;
      uploads.push_back({slot, offset, words});
    } else {
      ++factor_bypass;
      return false;
    }
    factors[slot].last_batch = current;
    job[2] = 0;
    job[3] = n + 1;
    job[4] = n + 1 + nnz;
    job[5] = n + 1 + 2 * nnz;
    job[6] = 2 * n + 1 + 2 * nnz;
    job[13] = slot + 1;
    return true;
  }

  void enqueue(Word kind, Word n, const std::size_t *columns, const std::size_t *rows,
               const double *values, const std::size_t *perm, const double *diag_or_x,
               const double *rhs, Word generation = 0) {
    const auto nnz = columns[n];
    Job job{kind, n};
    if (kind != 0 || !use_cached_factor(job, generation, n, nnz, columns, rows,
                                       values, perm, diag_or_x)) {
      job[2] = append(columns, n + 1);
      job[3] = append(rows, nnz);
      job[4] = append(values, nnz);
      job[5] = append(perm, perm ? n : 0);
      job[6] = append(diag_or_x, n);
    }
    job[7] = append(rhs, n);
    job[8] = reserve_output(n);
    job[9] = append(nullptr, kind == 0 ? n : 0);
    jobs.push_back(job);
  }

  void add(Word kind, Word n, const std::size_t *columns, const std::size_t *rows,
           const double *values, const std::size_t *perm, const double *diag_or_x,
           const double *rhs, double *output, bool replace, Word generation) {
    enqueue(kind, n, columns, rows, values, perm, diag_or_x, rhs, generation);
    if (replace) {
      const auto result = run(true);
      std::memcpy(output, result.data(), n * sizeof(Word));
      return;
    }
    expect(output, n);
    if (jobs.size() == batch_limit)
      run();
  }

  int factor(Word n, const std::size_t *ap, const std::size_t *ai,
             const double *ax, const std::size_t *lnz, const std::size_t *tree,
             const std::int8_t *signs, bool regularize, double eps, double delta,
             std::size_t *lp, std::size_t *li, double *lx, std::size_t lnnz,
             double *diagonal, double *inverse, std::size_t *positive,
             std::size_t *regularized, int status, bool replace) {
    std::vector<double> sign_values(n);
    if (regularize)
      for (Word i = 0; i < n; ++i)
        sign_values[i] = signs[i];
    const auto input_nnz = ap[n];
    const auto total = 4 + 3 * n + 2 * lnnz;
    jobs.push_back({2, n, append(ap, n + 1), append(ai, input_nnz),
        append(ax, input_nnz), append(lnz, n), append(tree, n),
        append(sign_values.data(), n), reserve_output(total),
        append(nullptr, 5 * n), lnnz, regularize, std::bit_cast<Word>(eps),
        std::bit_cast<Word>(delta)});
    if (replace) {
      const auto result = run(true);
      Word metadata[3];
      std::memcpy(metadata, result.data(), sizeof(metadata));
      *regularized = metadata[2];
      if (metadata[0] != 0)
        return 1;
      *positive = metadata[1];
      const char *out = result.data() + sizeof(metadata);
      for (const auto &[dest, size] : std::array<std::pair<void *, Word>, 5>{{
             {lp, n + 1}, {li, lnnz}, {lx, lnnz}, {diagonal, n}, {inverse, n}}}) {
        std::memcpy(dest, out, size * sizeof(Word));
        out += size * sizeof(Word);
      }
      return 0;
    }
    const Word expected[] = {static_cast<Word>(status), *positive, *regularized};
    expect(expected, 3);
    expect(lp, n + 1);
    expect(li, lnnz);
    expect(lx, lnnz);
    expect(diagonal, n);
    expect(inverse, n);
    if (jobs.size() == batch_limit)
      run();
    return status;
  }
};

std::mutex lock;
Probe probe;
bool replace_mode() { return std::getenv("UMR_GPU_QDLDL_REPLACE") != nullptr; }
} // namespace

extern "C" int umr_qdldl_probe_mode() {
  if (!std::getenv("UMR_GPU_QDLDL_CUBIN")) return 0;
  return replace_mode() ? 2 : 1;
}

extern "C" void umr_qdldl_probe_record_v3(unsigned kind, std::uint64_t generation,
                                        std::size_t n,
    const std::size_t *columns, const std::size_t *rows, const double *values,
    const std::size_t *perm, const double *diag_or_x, const double *rhs, double *output) {
  try {
    const std::lock_guard guard(lock);
    if (!probe.context)
      probe.init(std::getenv("UMR_GPU_QDLDL_CUBIN"));
    const auto cached = std::getenv("UMR_GPU_QDLDL_CACHE") ? generation : 0;
    probe.add(kind, n, columns, rows, values, perm, diag_or_x, rhs, output, replace_mode(), cached);
  } catch (...) {
    // The isolated experimental process fails closed on CUDA errors.
    std::abort();
  }
}

extern "C" int umr_qdldl_probe_factor_mode() {
  if (!std::getenv("UMR_GPU_QDLDL_FACTOR")) return 0;
  return umr_qdldl_probe_mode();
}

extern "C" int umr_qdldl_probe_factor(std::size_t n, const std::size_t *ap,
    const std::size_t *ai, const double *ax, const std::size_t *lnz,
    const std::size_t *tree, const std::int8_t *signs, int regularize,
    double eps, double delta, std::size_t *lp, std::size_t *li, double *lx,
    std::size_t lnnz, double *diagonal, double *inverse, std::size_t *positive,
    std::size_t *regularized, int status) {
  try {
    const std::lock_guard guard(lock);
    if (!probe.context)
      probe.init(std::getenv("UMR_GPU_QDLDL_CUBIN"));
    return probe.factor(n, ap, ai, ax, lnz, tree, signs, regularize != 0, eps,
                        delta, lp, li, lx, lnnz, diagonal, inverse, positive,
                        regularized, status, replace_mode());
  } catch (...) {
    std::abort();
  }
}

extern "C" int umr_qdldl_probe_finish() {
  try {
    const std::lock_guard guard(lock);
    probe.run();
    std::fprintf(stderr,
                 "qdldl_gpu mode=%s batch_launches=%llu solve_calls=%llu solve_elements=%llu "
                 "solve_mismatches=%llu refinement_residual_calls=%llu refinement_residual_elements=%llu "
                 "refinement_residual_mismatches=%llu factor_calls=%llu factor_words=%llu factor_mismatches=%llu\n",
                 replace_mode() ? "replace" : "oracle", probe.batches,
                 probe.count[0], probe.elements[0], probe.mismatches[0],
                 probe.count[1], probe.elements[1], probe.mismatches[1],
                 probe.count[2], probe.elements[2], probe.mismatches[2]);
    std::fprintf(stderr, "qdldl_factor_cache hits=%llu misses=%llu bypass=%llu\n",
                 probe.factor_hits, probe.factor_misses, probe.factor_bypass);
    const bool covered = (!std::getenv("UMR_GPU_QDLDL_CACHE") || probe.factor_hits) &&
                         probe.count[0] && probe.count[1] &&
                         (!umr_qdldl_probe_factor_mode() || probe.count[2]);
    return covered && probe.mismatches == std::array<Word, 3>{} ? 0 : 1;
  } catch (...) {
    return 1;
  }
}

extern "C" void *umr_gpu_qdldl_batch_create(const char *cubin) {
  if (!cubin) return nullptr;
  try {
    auto batch = std::make_unique<Probe>();
    batch->init(cubin);
    return batch.release();
  } catch (...) {
    return nullptr;
  }
}

extern "C" int umr_gpu_qdldl_solve_batch_v3(
    void *batch, const UmrQdldlSolveJob *jobs, std::size_t count) {
  if (!batch || (count && !jobs)) return 1;
  auto &probe = *static_cast<Probe *>(batch);
  // A failed submission may have asynchronous operations in flight, so the
  // caller must destroy the handle rather than try another batch.
  if (!probe.jobs.empty()) return 1;
  try {
    for (std::size_t begin = 0; begin < count;) {
      const auto chunk = std::min(count - begin, batch_limit);
      for (std::size_t i = 0; i < chunk; ++i) {
        const auto &job = jobs[begin + i];
        if (!job.n || !job.columns || !job.permutation || !job.inverse_diagonal ||
            !job.rhs || !job.output || (job.columns[job.n] && (!job.rows || !job.values)))
          return 1;
        probe.enqueue(0, job.n, job.columns, job.rows, job.values, job.permutation,
                      job.inverse_diagonal, job.rhs, job.generation);
      }
      const auto result = probe.run(true);
      std::size_t offset = 0;
      for (std::size_t i = 0; i < chunk; ++i) {
        const auto &job = jobs[begin + i];
        std::memcpy(job.output, result.data() + offset * sizeof(double), job.n * sizeof(double));
        offset += job.n;
      }
      begin += chunk;
    }
    return 0;
  } catch (...) {
    return 1;
  }
}

extern "C" void umr_gpu_qdldl_batch_destroy(void *batch) {
  delete static_cast<Probe *>(batch);
}

extern "C" std::uint64_t umr_gpu_qdldl_cache_hits_v3(const void *batch) {
  return batch ? static_cast<const Probe *>(batch)->factor_hits : 0;
}
