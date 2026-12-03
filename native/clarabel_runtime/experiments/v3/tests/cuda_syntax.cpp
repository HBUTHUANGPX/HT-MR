#include <cmath>
#include <bit>
#define __device__
#define __global__
struct Dimensions { unsigned x; } blockIdx, blockDim, threadIdx;
double __dmul_rn(double x, double y) { return x * y; }
double __dsub_rn(double x, double y) { return x - y; }
double __dadd_rn(double x, double y) { return x + y; }
double __ddiv_rn(double x, double y) { return x / y; }
double __longlong_as_double(unsigned long long bits) { return std::bit_cast<double>(bits); }
#include "../qdldl_solve.cu"
