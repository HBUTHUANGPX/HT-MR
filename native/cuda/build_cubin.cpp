// Offline compiler. The application loads the generated CUBIN with libcuda.
#include <nvrtc.h>

#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void check(nvrtcResult result) {
  if (result != NVRTC_SUCCESS)
    throw std::runtime_error(nvrtcGetErrorString(result));
}

struct Program {
  nvrtcProgram handle = nullptr;
  ~Program() {
    if (handle)
      nvrtcDestroyProgram(&handle);
  }
};
} // namespace

int main(int argc, char **argv) try {
  if (argc != 4)
    throw std::invalid_argument("Usage: build_cubin source.cu sm_89 output.cubin");
  std::ifstream in(argv[1]);
  if (!in)
    throw std::runtime_error("Cannot open CUDA source");
  const std::string source{std::istreambuf_iterator<char>(in), {}};
  Program program;
  check(nvrtcCreateProgram(&program.handle, source.c_str(), argv[1], 0, nullptr,
                           nullptr));
  const std::string arch = std::string("--gpu-architecture=") + argv[2];
  const char *options[] = {arch.c_str(), "--std=c++17", "--fmad=false",
                           "--ftz=false"};
  const auto compiled = nvrtcCompileProgram(program.handle, 4, options);
  std::size_t log_size = 0;
  check(nvrtcGetProgramLogSize(program.handle, &log_size));
  std::string log(log_size, '\0');
  if (log_size > 1) {
    check(nvrtcGetProgramLog(program.handle, log.data()));
    std::cerr << log.c_str();
  }
  check(compiled);
  std::size_t size = 0;
  check(nvrtcGetCUBINSize(program.handle, &size));
  std::vector<char> image(size);
  check(nvrtcGetCUBIN(program.handle, image.data()));
  std::ofstream out(argv[3], std::ios::binary);
  if (!out.write(image.data(), static_cast<std::streamsize>(size)))
    throw std::runtime_error("Cannot write CUBIN");
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
