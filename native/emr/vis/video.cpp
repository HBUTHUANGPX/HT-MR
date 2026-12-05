#include "video.hpp"
#include "umr/process.hpp"
#include "umr/video_writer.hpp"
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <limits>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;
namespace htmr::emr::vis {
namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
constexpr auto encoder_timeout = std::chrono::seconds(120);
void check(int code, const char *operation) {
  if (code)
    throw std::runtime_error(std::string(operation) + ": " +
                             std::strerror(code));
}
void close_fd(int &fd) noexcept {
  if (fd >= 0) {
    ::close(fd);
    fd = -1;
  }
}
void validate(const Image &image) {
  if (image.width <= 0 || image.height <= 0 ||
      size_t(image.width) >
          std::numeric_limits<size_t>::max() / 3 / size_t(image.height) ||
      image.pixels.size() != size_t(image.width) * size_t(image.height) * 3)
    throw std::invalid_argument(
        "video frame must contain width*height*3 RGB bytes");
}
void validate_fps(double fps) {
  if (!std::isfinite(fps) || fps <= 0)
    throw std::invalid_argument("video fps must be finite and positive");
}
void make_pipe(int (&fds)[2]) {
  if (pipe2(fds, O_CLOEXEC))
    check(errno, "video pipe");
  // Do not let a closed caller stdin/stdout/stderr collide with spawn dup2.
  for (auto &fd : fds)
    if (fd <= STDERR_FILENO) {
      int promoted = fcntl(fd, F_DUPFD_CLOEXEC, STDERR_FILENO + 1);
      if (promoted < 0)
        check(errno, "video pipe descriptor");
      close_fd(fd);
      fd = promoted;
    }
}
void nonblocking(int fd) {
  int flags = fcntl(fd, F_GETFL);
  if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0)
    check(errno, "video nonblocking pipe");
}
// Block SIGPIPE only in this thread, preserving both the caller's signal mask
// and any already pending SIGPIPE. A dead ffmpeg must not kill the application.
class PipeSignal {
  sigset_t set_{}, old_{};
  bool had_ = false;

public:
  PipeSignal() {
    sigemptyset(&set_);
    sigaddset(&set_, SIGPIPE);
    check(pthread_sigmask(SIG_BLOCK, &set_, &old_), "block SIGPIPE");
    sigset_t pending{};
    sigpending(&pending);
    had_ = sigismember(&pending, SIGPIPE) == 1;
  }
  ~PipeSignal() {
    if (!had_) {
      timespec zero{};
      while (sigtimedwait(&set_, nullptr, &zero) < 0 && errno == EINTR) {
      }
    }
    pthread_sigmask(SIG_SETMASK, &old_, nullptr);
  }
};

// posix_spawnp is a shell-free fork/exec equivalent that is safe when the
// rendering application already has worker threads. Poll both pipes together
// so encoder diagnostics cannot deadlock a frame write. Retain only a log tail.
class Encoder {
  pid_t pid_ = -1;
  int input_ = -1, output_ = -1, status_ = 0;
  std::string log_;
  bool closed_ = false;
  void drain() {
    std::array<char, 4096> data{};
    // Bound each drain so a noisy child cannot starve the timeout/write checks.
    for (int i = 0; output_ >= 0 && i < 16; ++i) {
      auto n = ::read(output_, data.data(), data.size());
      if (n > 0) {
        log_.append(data.data(), size_t(n));
        if (log_.size() > 16384)
          log_.erase(0, log_.size() - 16384);
      } else if (!n) {
        close_fd(output_);
        break;
      } else if (errno == EINTR)
        continue;
      else if (errno == EAGAIN || errno == EWOULDBLOCK)
        break;
      else
        check(errno, "read ffmpeg diagnostics");
    }
  }
  bool running() {
    if (pid_ < 0)
      return false;
    pid_t result;
    do {
      result = waitpid(pid_, &status_, WNOHANG);
    } while (result < 0 && errno == EINTR);
    if (result < 0) {
      int error = errno;
      if (error == ECHILD)
        pid_ = -1;
      check(error, "wait ffmpeg");
    }
    if (result == 0)
      return true;
    pid_ = -1;
    return false;
  }
  void abort() noexcept {
    close_fd(input_);
    if (pid_ >= 0) {
      ::kill(pid_, SIGKILL);
      while (waitpid(pid_, &status_, 0) < 0 && errno == EINTR) {
      }
      pid_ = -1;
    }
    close_fd(output_);
  }
  std::runtime_error error(const std::string &what) const {
    return std::runtime_error(what + (log_.empty() ? "" : "\n" + log_));
  }

public:
  explicit Encoder(const std::vector<std::string> &command) {
    int in[2] = {-1, -1}, out[2] = {-1, -1};
    posix_spawn_file_actions_t actions;
    check(posix_spawn_file_actions_init(&actions), "ffmpeg spawn actions");
    try {
      make_pipe(in);
      make_pipe(out);
      nonblocking(in[1]);
      nonblocking(out[0]);
      check(posix_spawn_file_actions_adddup2(&actions, in[0], STDIN_FILENO),
            "ffmpeg stdin");
      check(posix_spawn_file_actions_adddup2(&actions, out[1], STDOUT_FILENO),
            "ffmpeg stdout");
      check(posix_spawn_file_actions_adddup2(&actions, out[1], STDERR_FILENO),
            "ffmpeg stderr");
      for (int fd : {in[0], in[1], out[0], out[1]})
        check(posix_spawn_file_actions_addclose(&actions, fd),
              "ffmpeg close descriptor");
      std::vector<char *> argv;
      for (const auto &s : command)
        argv.push_back(const_cast<char *>(s.c_str()));
      argv.push_back(nullptr);
      check(
          posix_spawnp(&pid_, argv[0], &actions, nullptr, argv.data(), environ),
          "start ffmpeg");
      input_ = in[1];
      in[1] = -1;
      output_ = out[0];
      out[0] = -1;
    } catch (...) {
      for (auto *fd : {&in[0], &in[1], &out[0], &out[1]})
        close_fd(*fd);
      posix_spawn_file_actions_destroy(&actions);
      throw;
    }
    for (auto *fd : {&in[0], &in[1], &out[0], &out[1]})
      close_fd(*fd);
    posix_spawn_file_actions_destroy(&actions);
  }
  Encoder(const Encoder &) = delete;
  Encoder &operator=(const Encoder &) = delete;
  ~Encoder() { abort(); }
  void append(const std::vector<uint8_t> &bytes) {
    if (closed_)
      throw error("ffmpeg writer is closed");
    try {
      PipeSignal guard;
      size_t offset = 0;
      auto deadline = Clock::now() + encoder_timeout;
      while (offset < bytes.size()) {
        drain();
        if (!running()) {
          drain();
          throw error("ffmpeg exited before accepting the frame");
        }
        if (Clock::now() > deadline)
          throw error("timed out writing ffmpeg frame");
        pollfd fds[2] = {{input_, POLLOUT, 0}, {output_, POLLIN, 0}};
        int ready = poll(fds, 2, 100);
        if (ready < 0) {
          if (errno == EINTR)
            continue;
          check(errno, "poll ffmpeg");
        }
        if (fds[1].revents)
          drain();
        if (fds[0].revents & POLLOUT) {
          auto n = ::write(input_, bytes.data() + offset,
                           std::min<size_t>(65536, bytes.size() - offset));
          if (n > 0) {
            offset += size_t(n);
            deadline = Clock::now() + encoder_timeout;
          } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK ||
                               errno == EINTR))
            continue;
          else {
            drain();
            throw error("failed writing ffmpeg frame");
          }
        }
        if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
          drain();
          throw error("ffmpeg closed its input pipe");
        }
      }
    } catch (...) {
      closed_ = true;
      abort();
      throw;
    }
  }
  void close() {
    if (closed_)
      throw error("ffmpeg writer is already closed");
    closed_ = true;
    close_fd(input_);
    try {
      auto deadline = Clock::now() + encoder_timeout;
      while (running()) {
        drain();
        if (Clock::now() > deadline)
          throw error("timed out finishing ffmpeg");
        pollfd fd{output_, POLLIN, 0};
        if (poll(&fd, 1, 20) < 0 && errno != EINTR)
          check(errno, "poll ffmpeg completion");
      }
      drain();
      close_fd(output_);
      if (!WIFEXITED(status_) || WEXITSTATUS(status_) != 0)
        throw error("ffmpeg encoding failed (" +
                    (WIFEXITED(status_)
                         ? "exit " + std::to_string(WEXITSTATUS(status_))
                         : "signal " + std::to_string(WTERMSIG(status_))) +
                    ")");
    } catch (...) {
      abort();
      throw;
    }
  }
};

std::vector<std::string> input_command(int width, int height,
                                       const std::string &fps) {
  return {umr::native_ffmpeg().string(),
          "-hide_banner",
          "-loglevel",
          "error",
          "-nostdin",
          "-y",
          "-f",
          "rawvideo",
          "-vcodec",
          "rawvideo",
          "-pix_fmt",
          "rgb24",
          "-s",
          std::to_string(width) + "x" + std::to_string(height),
          "-r",
          fps,
          "-i",
          "pipe:0",
          "-an"};
}
std::string destination(const fs::path &path) {
  // Absolute paths prevent a leading '-' or protocol-looking filename becoming
  // an ffmpeg option or URL. No shell quoting or interpretation is involved.
  auto absolute = fs::absolute(path);
  fs::create_directories(absolute.parent_path());
  return absolute.string();
}
FrameSource vector_source(const std::vector<Image> &frames) {
  return [&frames, i = size_t(0)](Image &frame) mutable {
    if (i == frames.size())
      return false;
    frame = frames[i++];
    return true;
  };
}
} // namespace

Image pad_to_even(const Image &image) {
  validate(image);
  if (image.width == std::numeric_limits<int>::max() ||
      image.height == std::numeric_limits<int>::max())
    throw std::invalid_argument("image dimensions too large to pad");
  int w = image.width + (image.width % 2),
      h = image.height + (image.height % 2);
  if (size_t(w) > std::numeric_limits<size_t>::max() / 3 / size_t(h))
    throw std::invalid_argument("padded image dimensions overflow");
  Image out{w, h, std::vector<uint8_t>(size_t(w) * h * 3)};
  for (int y = 0; y < h; ++y) {
    auto *source = image.pixels.data() +
                   size_t(std::min(y, image.height - 1)) * image.width * 3;
    auto *target = out.pixels.data() + size_t(y) * w * 3;
    std::copy_n(source, size_t(image.width) * 3, target);
    if (w != image.width)
      std::copy_n(source + size_t(image.width - 1) * 3, 3,
                  target + size_t(image.width) * 3);
  }
  return out;
}

struct VideoWriter::Impl {
  fs::path path;
  double fps, quality;
  int width = 0, height = 0;
  bool closed = false;
  std::string failure;
  std::unique_ptr<Encoder> encoder;
  Impl(fs::path p, double f, double q)
      : path(std::move(p)), fps(f), quality(q) {}
};
VideoWriter::VideoWriter(const fs::path &path, double fps, double quality) {
  validate_fps(fps);
  if (!std::isfinite(quality) || quality < 1 || quality > 10)
    throw std::invalid_argument("video quality must be between 1 and 10");
  impl_ = std::make_unique<Impl>(path, fps, quality);
}
VideoWriter::~VideoWriter() {
  try {
    close();
  } catch (...) {
  }
}
void VideoWriter::append(const Image &image) {
  auto &s = *impl_;
  if (s.closed)
    throw std::runtime_error("video writer is closed" +
                             (s.failure.empty() ? "" : ": " + s.failure));
  validate(image);
  if (s.encoder && (image.width != s.width || image.height != s.height))
    throw std::invalid_argument(
        "video frame dimensions differ from the first frame");
  // One optional padded frame; even-sized input is written without copying.
  Image padded;
  const Image *frame = &image;
  if (image.width % 2 || image.height % 2) {
    padded = pad_to_even(image);
    frame = &padded;
  }
  try {
    if (!s.encoder) {
      auto command = input_command(frame->width, frame->height,
                                   umr::video_fps_fraction(s.fps));
      // imageio_ffmpeg libx264 quality mapping: int((1 - quality/10) * 51).
      // In particular, the original vis/video.py default quality=8 uses CRF 10.
      command.insert(command.end(),
                     {"-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf",
                      std::to_string(int((1. - s.quality / 10.) * 51.)), "-f",
                      "mp4", destination(s.path)});
      s.encoder = std::make_unique<Encoder>(command);
      s.width = image.width;
      s.height = image.height;
    }
    s.encoder->append(frame->pixels);
  } catch (const std::exception &e) {
    s.closed = true;
    s.failure = e.what();
    s.encoder.reset();
    throw;
  }
}
void VideoWriter::close() {
  auto &s = *impl_;
  if (s.closed) {
    if (!s.failure.empty())
      throw std::runtime_error(s.failure);
    return;
  }
  s.closed = true;
  try {
    if (!s.encoder)
      throw std::invalid_argument("no frames to write");
    s.encoder->close();
    s.encoder.reset();
  } catch (const std::exception &e) {
    s.failure = e.what();
    s.encoder.reset();
    throw;
  }
}
void concat_mp4(const fs::path &out, const std::vector<fs::path> &paths) {
  auto output = fs::absolute(out);
  fs::create_directories(output.parent_path());
  auto manifest = output;
  manifest.replace_extension(".txt");
  std::ofstream stream(manifest);
  if (!stream)
    throw std::runtime_error("cannot write concat manifest: " +
                             manifest.string());
  for (const auto &path : paths) {
    const auto relative =
        fs::absolute(path).lexically_relative(output.parent_path()).string();
    if (relative.find_first_of("\r\n") != std::string::npos)
      throw std::invalid_argument("concat input path contains a newline");
    stream << "file '";
    for (char c : relative) {
      if (c == '\'')
        stream << "'\\''";
      else
        stream << c;
    }
    stream << "'\n";
  }
  stream.close();
  if (!stream)
    throw std::runtime_error("failed writing concat manifest");
  Encoder encoder({umr::native_ffmpeg().string(), "-y", "-loglevel", "error",
                   "-f", "concat", "-safe", "0", "-i", manifest.string(), "-c",
                   "copy", output.string()});
  encoder.close();
}
fs::path write_mp4(const fs::path &path, const FrameSource &next, double fps,
                   double quality) {
  VideoWriter writer(path, fps, quality);
  Image frame;
  while (next(frame))
    writer.append(frame);
  writer.close();
  return path;
}
fs::path write_mp4(const fs::path &path, const std::vector<Image> &frames,
                   double fps, double quality) {
  return write_mp4(path, vector_source(frames), fps, quality);
}
fs::path write_png(const fs::path &path, const Image &image) {
  validate(image);
  auto command = input_command(image.width, image.height, "1");
  command.insert(command.end(), {"-frames:v", "1", "-vcodec", "png", "-pix_fmt",
                                 "rgb24", "-threads", "1", "-f", "image2",
                                 "-update", "1", destination(path)});
  Encoder encoder(command);
  encoder.append(image.pixels);
  encoder.close();
  return path;
}
fs::path write_gif(const fs::path &path, const FrameSource &next, double fps,
                   int loop) {
  validate_fps(fps);
  if (loop < 0 || loop > 65535)
    throw std::invalid_argument("GIF loop must be between 0 and 65535");
  // PIL uses max(10, round(1000/fps)) milliseconds, then truncates to 10 ms
  // units. Implement Python's ties-to-even without depending on the caller's
  // floating-point rounding mode.
  double raw_ms = 1000. / fps, ms = std::floor(raw_ms);
  if (raw_ms - ms > .5 || (raw_ms - ms == .5 && std::fmod(ms, 2.) != 0.))
    ms += 1.;
  double delay = std::floor(std::max(10., ms) / 10.);
  if (!std::isfinite(delay) || delay > 65535.)
    throw std::invalid_argument("GIF frame delay exceeds 65535 centiseconds");
  int ticks = int(delay);
  Image frame;
  if (!next(frame))
    throw std::invalid_argument("no frames to write");
  validate(frame);
  int width = frame.width, height = frame.height;
  auto command = input_command(width, height, "100/" + std::to_string(ticks));
  command.insert(command.end(),
                 {"-filter_complex_threads", "1", "-filter_complex",
                  "[0:v]split[a][b];[a]palettegen=stats_mode=single:reserve_"
                  "transparent=0[p];[b][p]paletteuse=new=1",
                  "-threads", "1", "-loop", std::to_string(loop),
                  "-final_delay", std::to_string(ticks), "-gifflags",
                  "-offsetting-transdiff", "-f", "gif", destination(path)});
  Encoder encoder(command);
  do {
    validate(frame);
    if (frame.width != width || frame.height != height)
      throw std::invalid_argument(
          "GIF frame dimensions differ from the first frame");
    encoder.append(frame.pixels);
  } while (next(frame));
  encoder.close();
  return path;
}
fs::path write_gif(const fs::path &path, const std::vector<Image> &frames,
                   double fps, int loop) {
  return write_gif(path, vector_source(frames), fps, loop);
}
} // namespace htmr::emr::vis
