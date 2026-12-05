#pragma once
#include "runner.hpp"
namespace htmr::emr {
struct CliOptions {
 RunnerOptions runner;
 std::vector<std::string> motion,grab;
 std::filesystem::path grab_root,body_models,out_dir;
 double grab_fps=30.;
 int devices=1;
 std::optional<int> bucket,max_frames;
 bool help=false;
};
CliOptions parse_cli_options(const std::vector<std::string>&);
std::vector<std::filesystem::path> resolve_motion_inputs(const std::vector<std::string>&,const std::filesystem::path&repository,const std::filesystem::path&data_root);
std::vector<std::string> output_clip_names(const std::vector<std::filesystem::path>&,const std::vector<std::string>&grab);
std::filesystem::path cli_repository_root(const std::filesystem::path& executable,const std::filesystem::path& source_fallback);
std::filesystem::path environment_root(const char*variable,const std::filesystem::path&fallback,const std::filesystem::path&repository);
}
