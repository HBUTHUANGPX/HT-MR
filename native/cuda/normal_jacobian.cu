// One block per independently sized problem. Offset entries are in doubles.
extern "C" __global__ void normal_jacobian(const unsigned long long *offsets,
                                          const double *normals,
                                          const double *rotation, double *out,
                                          unsigned arithmetic) {
  const auto problem = blockIdx.x;
  const auto start = offsets[problem];
  const auto width = (offsets[problem + 1] - start) / 3;
  const double *n = normals + 3ull * problem;
  const double skew[9] = {-0.0, n[2], -n[1], -n[2], -0.0,
                          n[0], n[1], -n[0], -0.0};
  for (auto i = static_cast<unsigned long long>(threadIdx.x);
       i < 3 * width; i += blockDim.x) {
    const auto col = i % width;
    const auto row = i / width;
    const double *a = skew + 3 * row;
    const double *b = rotation + start + col;
    const double product = __dmul_rn(a[0], b[0]);
    const double second = __dmul_rn(a[1], b[width]);
    const double third = __dmul_rn(a[2], b[2 * width]);
    double value;
    if (arithmetic == 1) {
      value = __fma_rn(a[0], b[0], 0.0);
      value = __fma_rn(a[1], b[width], value);
      value = __fma_rn(a[2], b[2 * width], value);
    } else if (arithmetic == 2) {
      value = __dadd_rn(__dadd_rn(__dadd_rn(0.0, product), second), third);
    } else if (arithmetic == 3) {
      value = __fma_rn(a[1], b[width], product);
      value = __fma_rn(a[2], b[2 * width], value);
    } else {
      value = __dadd_rn(__dadd_rn(product, second), third);
    }
    out[start + i] = value;
  }
}
