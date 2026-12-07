#include <cmath>
#include <bit>
#include <condition_variable>
#include <mutex>
class MockBarrier {
 std::mutex mutex; std::condition_variable cv; unsigned total, arrived=0, generation=0;
 public: explicit MockBarrier(unsigned n):total(n) {}
 void arrive_and_wait() {
  std::unique_lock lock(mutex); const auto previous=generation;
  if (++arrived==total) {arrived=0; ++generation; cv.notify_all();}
  else cv.wait(lock,[&]{return generation!=previous;});
 }
};
#define __device__
#define __global__
#define __shared__ static
struct Dimensions { unsigned x; };
thread_local Dimensions blockIdx, blockDim, threadIdx;
MockBarrier *mock_block_barrier;
void __syncthreads() {mock_block_barrier->arrive_and_wait();}
double __dmul_rn(double x, double y) { return x * y; }
double __dsub_rn(double x, double y) { return x - y; }
double __dadd_rn(double x, double y) { return x + y; }
double __ddiv_rn(double x, double y) { return x / y; }
double __longlong_as_double(unsigned long long bits) { return std::bit_cast<double>(bits); }
long long __double_as_longlong(double x) {return std::bit_cast<long long>(x);}
#include "../qdldl_solve.cu"
