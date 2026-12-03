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
long long __double_as_longlong(double x) {return std::bit_cast<long long>(x);}
#include "../qdldl_solve.cu"
