#include <unistd.h>

#include <array>
#include <filesystem>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "common/platform.hpp"

#ifndef HTMR_VERSION_STRING
#define HTMR_VERSION_STRING "3.1.0"
#endif

namespace {

constexpr int kExitOk = 0;
constexpr int kExitUsageError = 2;
constexpr int kExitCommandNotFound = 127;

struct DomainDescriptor {
  std::string_view name;
  std::string_view binary_name;
  std::string_view summary;
};

constexpr std::array<DomainDescriptor, 3> kDomains{{
    {"spark", "spark-native",
     "Two-stage kinodynamic retargeting, trajectory editing & benchmarking"},
    {"emr", "emr-native", "Whole-body locomotion, dexterous hand & human-object interaction (HOI)"},
    {"umr", "umr-native", "Unified mesh/correspondence retargeting, HSI & Viser visualization"},
}};

void print_usage(std::ostream& os) {
  os << "Usage: htmr <domain> [subcommand] [options...]\n"
     << "       htmr [--help | --version]\n\n"
     << "Domains:\n";
  for (const auto& domain : kDomains) {
    os << "  " << domain.name;
    for (std::size_t pad = domain.name.size(); pad < 8; ++pad) {
      os.put(' ');
    }
    os << domain.summary << '\n';
  }
  os << "\nExamples:\n"
     << "  htmr spark retarget --target g1 --source motion.npz --out out.npz "
        "--stage kdto\n"
     << "  htmr spark benchmark --target piplus --source motion.npz --frames "
        "120\n"
     << "  htmr emr locomotion retarget --help\n"
     << "  htmr umr retarget --help\n";
}

std::optional<DomainDescriptor> find_domain(std::string_view token) {
  for (const auto& domain : kDomains) {
    if (domain.name == token) {
      return domain;
    }
  }
  return std::nullopt;
}

std::optional<std::filesystem::path> resolve_domain_binary(const DomainDescriptor& domain) {
  const std::filesystem::path self = htmr::common::executable_path();
  const std::filesystem::path base_dir =
      self.empty() ? std::filesystem::current_path() : self.parent_path();

  const std::array<std::filesystem::path, 2> candidates{{
      base_dir / domain.binary_name,
      base_dir.parent_path() / domain.name / domain.binary_name,
  }};

  for (const auto& candidate : candidates) {
    std::error_code ec;
    if (std::filesystem::is_regular_file(candidate, ec) && ::access(candidate.c_str(), X_OK) == 0) {
      return std::filesystem::weakly_canonical(candidate, ec);
    }
  }
  return std::nullopt;
}

}  // namespace

int main(int argc, char** argv) {
  const std::span<char*> args(argv, static_cast<std::size_t>(argc));
  if (args.size() < 2) {
    print_usage(std::cerr);
    return kExitUsageError;
  }

  const std::string_view first(args[1]);
  if (first == "--help" || first == "-h" || first == "help") {
    print_usage(std::cout);
    return kExitOk;
  }
  if (first == "--version" || first == "-V" || first == "version") {
    std::cout << "htmr " << HTMR_VERSION_STRING << '\n';
    return kExitOk;
  }

  const auto domain = find_domain(first);
  if (!domain.has_value()) {
    std::cerr << "error: unknown domain '" << first << "'\n\n";
    print_usage(std::cerr);
    return kExitUsageError;
  }

  const auto target_binary = resolve_domain_binary(*domain);
  if (!target_binary.has_value()) {
    std::cerr << "error: domain executable '" << domain->binary_name
              << "' is not built or installed alongside htmr\n";
    return kExitCommandNotFound;
  }

  std::string target_storage = target_binary->string();
  std::vector<char*> child_argv;
  child_argv.reserve(args.size());
  child_argv.push_back(target_storage.data());
  for (std::size_t i = 2; i < args.size(); ++i) {
    child_argv.push_back(args[i]);
  }
  child_argv.push_back(nullptr);

  ::execv(target_storage.c_str(), child_argv.data());
  std::cerr << "error: failed to execute '" << target_storage << "'\n";
  return kExitCommandNotFound;
}
