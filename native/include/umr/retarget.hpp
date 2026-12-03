#pragma once
#include "umr/source_setup.hpp"
#include <functional>
#include <iosfwd>
namespace umr {
struct RetargetHooks {
  std::function<void()> on_compute_begin;
  std::function<void()> on_compute_end;
  std::function<void()> check_cancelled;
};
void retarget_smpl_cached(Value args, const std::filesystem::path &root);
void retarget_smpl_cached(Value args, const std::filesystem::path &root,
                          std::ostream &log, bool report_progress,
                          const RetargetHooks *hooks = nullptr);
}
