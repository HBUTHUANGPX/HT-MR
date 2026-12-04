#include "umr/profile.hpp"
#include <cstdlib>
#include <exception>
#include <iostream>
#include <map>
#include <string_view>
#ifdef __APPLE__
extern "C" __attribute__((weak)) int umr_diagnostic_cpp_new_observer_present() { return 0; }
#else
extern "C" int umr_diagnostic_cpp_new_observer_present() __attribute__((weak));
#endif
namespace umr {
using Clock = std::chrono::steady_clock;
struct ProfileState {
  Value report;
  Clock::time_point start;
  bool deep = false;
  bool deep_region = false;
  struct Entry { double seconds = 0.; uint64_t calls = 0; };
  std::map<std::string_view, Entry> deep_stages;
  std::map<std::string_view, uint64_t> deep_counts;
  struct Allocations { uint64_t calls = 0, bytes = 0; };
  Allocations cpp_new_total;
  std::map<std::string_view, Allocations> cpp_new_stages;
};
static thread_local ProfileState *current = nullptr;
static thread_local bool recording = false;
struct RecordingGuard {
  bool previous = recording;
  RecordingGuard() { recording = true; }
  ~RecordingGuard() { recording = previous; }
};
// Called only by the optional offline benchmark operator-new observer.
extern "C" void umr_diagnostic_cpp_new(uint64_t bytes) noexcept {
  if (current && current->deep && current->deep_region && !recording) {
    ++current->cpp_new_total.calls;
    current->cpp_new_total.bytes += bytes;
  }
}
ProfileRun::ProfileRun(Value *report) : report_(report) {
  RecordingGuard guard;
  auto *enabled = getenv("UMR_BATCH_PROFILE");
  if (!enabled || std::string_view(enabled) != "1")
    return;
  previous_ = current;
  state_ = new ProfileState{Value::object(), Clock::now()};
  const auto *deep = getenv("UMR_DEEP_PROFILE");
#ifdef UMR_DEEP_DIAGNOSTICS
  state_->deep = deep && std::string_view(deep) == "1";
#else
  (void)deep;
#endif
  exceptions_ = std::uncaught_exceptions();
  state_->report.set("status", Value::string("ok"));
  state_->report.set("stages", Value::object());
  state_->report.set(
      "note",
      Value::string("Nested stages overlap; do not sum them as wall time."));
  current = state_;
}
ProfileRun::~ProfileRun() {
  RecordingGuard guard;
  if (!state_)
    return;
  current = previous_;
  try {
    if (state_->deep) {
      auto stages = Value::object(), counters = Value::object();
      for (const auto &[name, entry] : state_->deep_stages) {
        auto value = Value::object();
        value.set("seconds", Value::floating(entry.seconds));
        value.set("calls", Value::integer(std::to_string(entry.calls)));
        stages.set(std::string(name), value);
      }
      for (const auto &[name, count] : state_->deep_counts)
        counters.set(std::string(name), Value::integer(std::to_string(count)));
      state_->report.set("deep_stages", stages);
      state_->report.set("deep_counters", counters);
      auto allocations = Value::object();
      for (const auto &[name, entry] : state_->cpp_new_stages) {
        auto value = Value::object();
        value.set("calls", Value::integer(std::to_string(entry.calls)));
        value.set("requested_bytes", Value::integer(std::to_string(entry.bytes)));
        allocations.set(std::string(name), value);
      }
      state_->report.set("deep_cpp_new_by_stage", allocations);
      auto total = Value::object();
      total.set("calls", Value::integer(std::to_string(state_->cpp_new_total.calls)));
      total.set("requested_bytes", Value::integer(std::to_string(state_->cpp_new_total.bytes)));
      state_->report.set("deep_cpp_new_total", total);
      state_->report.set("deep_cpp_new_observer_enabled", Value::logical(
          umr_diagnostic_cpp_new_observer_present && umr_diagnostic_cpp_new_observer_present()));
    }
    if (std::uncaught_exceptions() > exceptions_)
      state_->report.set("status", Value::string("failed"));
    state_->report.set("call_seconds",
                       Value::floating(std::chrono::duration<double>(
                                           Clock::now() - state_->start)
                                           .count()));
    if (report_)
      *report_ = std::move(state_->report);
    else
      std::cout << "__UMR_STAGE_PROFILE__" << state_->report.json() << std::endl;
  } catch (...) {
  }
  delete state_;
}
ProfileStage::ProfileStage(const char *name) : state_(current), name_(name) {
  if (state_)
    start_ = Clock::now();
}
ProfileStage::~ProfileStage() {
  if (!state_)
    return;
  try {
    RecordingGuard guard;
    auto *stages = state_->report.find("stages");
    auto *entry = stages->find(name_);
    if (!entry) {
      auto v = Value::object();
      v.set("seconds", Value::floating(0));
      v.set("calls", Value::integer("0"));
      stages->set(name_, v);
      entry = stages->find(name_);
    }
    entry->find("seconds")->real +=
        std::chrono::duration<double>(Clock::now() - start_).count();
    auto *count = entry->find("calls");
    count->text = std::to_string(std::stoll(count->text) + 1);
  } catch (...) {
  }
}
#ifdef UMR_DEEP_DIAGNOSTICS
DeepProfileRegion::DeepProfileRegion() {
  if (current) { previous_ = current->deep_region; current->deep_region = true; }
}
DeepProfileRegion::~DeepProfileRegion() {
  if (current) current->deep_region = previous_;
}
bool deep_profile_enabled() noexcept { return current && current->deep && current->deep_region; }
void deep_profile_accumulate(const char *name, double seconds, uint64_t calls) noexcept {
  if (!deep_profile_enabled()) return;
  try {
    RecordingGuard guard;
    auto &entry = current->deep_stages[name];
    entry.seconds += seconds;
    entry.calls += calls;
  } catch (...) {}
}
void deep_profile_count(const char *name, uint64_t count) noexcept {
  if (!deep_profile_enabled()) return;
  try { RecordingGuard guard; current->deep_counts[name] += count; } catch (...) {}
}
DeepProfileStage::DeepProfileStage(const char *name)
    : name_(name), enabled_(deep_profile_enabled()) {
  if (enabled_) {
    allocation_calls_ = current->cpp_new_total.calls;
    allocation_bytes_ = current->cpp_new_total.bytes;
    start_ = Clock::now();
  }
}
DeepProfileStage::~DeepProfileStage() {
  if (enabled_) {
    deep_profile_accumulate(name_, std::chrono::duration<double>(Clock::now()-start_).count(), 1);
    try {
      RecordingGuard guard;
      auto &entry = current->cpp_new_stages[name_];
      entry.calls += current->cpp_new_total.calls - allocation_calls_;
      entry.bytes += current->cpp_new_total.bytes - allocation_bytes_;
    } catch (...) {}
  }
}
#endif
} // namespace umr
