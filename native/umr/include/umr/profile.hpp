#pragma once
#include "umr/value.hpp"
#include <chrono>
#include <cstdint>
#include <utility>
namespace umr {
struct ProfileState;
class ProfileRun {
  ProfileState *state_ = nullptr;
  ProfileState *previous_ = nullptr;
  Value *report_;
  int exceptions_ = 0;

public:
  explicit ProfileRun(Value *report = nullptr);
  ~ProfileRun();
  ProfileRun(const ProfileRun &) = delete;
};
class ProfileStage {
  ProfileState *state_;
  const char *name_;
  std::chrono::steady_clock::time_point start_;

public:
  explicit ProfileStage(const char *);
  ~ProfileStage();
  ProfileStage(const ProfileStage &) = delete;
};
template <class F> decltype(auto) profile_call(const char *name, F &&function) {
  ProfileStage stage(name);
  return std::forward<F>(function)();
}
// Diagnostic-only nested scopes. Requires both UMR_BATCH_PROFILE and
// UMR_DEEP_PROFILE. Names must have static lifetime.
#ifdef UMR_DEEP_DIAGNOSTICS
class DeepProfileRegion {
  bool previous_ = false;
public:
  DeepProfileRegion();
  ~DeepProfileRegion();
};
bool deep_profile_enabled() noexcept;
void deep_profile_accumulate(const char *, double, uint64_t) noexcept;
void deep_profile_count(const char *, uint64_t = 1) noexcept;
class DeepProfileStage {
  const char *name_;
  bool enabled_;
  std::chrono::steady_clock::time_point start_;
  uint64_t allocation_calls_ = 0, allocation_bytes_ = 0;
public:
  explicit DeepProfileStage(const char *);
  ~DeepProfileStage();
  DeepProfileStage(const DeepProfileStage &) = delete;
};
#else
class DeepProfileRegion {};
inline bool deep_profile_enabled() noexcept { return false; }
inline void deep_profile_accumulate(const char *, double, uint64_t) noexcept {}
inline void deep_profile_count(const char *, uint64_t = 1) noexcept {}
class DeepProfileStage {
public:
  explicit DeepProfileStage(const char *) {}
};
#endif
template <class F> decltype(auto) deep_profile_call(const char *name, F &&function) {
  DeepProfileStage stage(name);
  return std::forward<F>(function)();
}
} // namespace umr
