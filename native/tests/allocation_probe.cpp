// Offline diagnostic only. Counts C++ operator-new calls and requested bytes,
// not libc/Rust/ATen allocation calls, peak memory, live bytes or malloc time.
#include <cstdint>
#include <cstdlib>
#include <new>
extern "C" void umr_diagnostic_cpp_new(uint64_t) noexcept;
extern "C" int umr_diagnostic_cpp_new_observer_present() { return 1; }
namespace {
void *allocate(std::size_t bytes) {
  for (;;) {
    if (void *p = std::malloc(bytes ? bytes : 1)) {
      umr_diagnostic_cpp_new(bytes);
      return p;
    }
    auto handler = std::get_new_handler();
    if (!handler) throw std::bad_alloc();
    handler();
  }
}
void *aligned_allocate(std::size_t bytes, std::size_t alignment) {
  for (;;) {
    void *p = nullptr;
    if (!posix_memalign(&p, alignment, bytes ? bytes : 1)) {
      umr_diagnostic_cpp_new(bytes);
      return p;
    }
    auto handler = std::get_new_handler();
    if (!handler) throw std::bad_alloc();
    handler();
  }
}
}
void *operator new(std::size_t n) { return allocate(n); }
void *operator new[](std::size_t n) { return allocate(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }
void operator delete[](void *p, std::size_t) noexcept { std::free(p); }
void *operator new(std::size_t n, std::align_val_t a) { return aligned_allocate(n, static_cast<std::size_t>(a)); }
void *operator new[](std::size_t n, std::align_val_t a) { return aligned_allocate(n, static_cast<std::size_t>(a)); }
void operator delete(void *p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void *p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void *p, std::size_t, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void *p, std::size_t, std::align_val_t) noexcept { std::free(p); }
