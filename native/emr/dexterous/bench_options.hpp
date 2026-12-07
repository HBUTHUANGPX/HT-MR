#pragma once
#include "hand_pipeline.hpp"
#include "emr/config/registry.hpp"
#include <map>
#include <set>

namespace htmr::emr::dexterous {
struct BenchOptions {
  std::map<std::string,std::string> values;
  std::set<std::string> flags;
  std::vector<std::string> clips,methods,sides,subjects,frax_set;
  bool help=false;
  std::string get(const std::string&,const std::string& fallback="") const;
  bool has(const std::string&) const;
  int integer(const std::string&,int fallback) const;
  double number(const std::string&,double fallback) const;
};
BenchOptions parse_bench_options(int argc,char** argv);
struct BenchPaths {
  EmrRoots roots;
  std::filesystem::path repository,executable,root,mano,task,manifest,out,run,parts,queue;
  explicit BenchPaths(const BenchOptions&);
  std::filesystem::path resolve(const std::filesystem::path&) const;
  std::string show(const std::filesystem::path&) const;
};
umr::Value read_bench_json(const std::filesystem::path&);
void write_bench_json(const std::filesystem::path&,const umr::Value&);
std::string bench_sha1(const std::string&);
std::string bench_json(const umr::Value&,bool sort_keys=false);
umr::Value bench_strings(const std::vector<std::string>&);
umr::Value load_bench_task(const BenchOptions&,const BenchPaths&);
umr::Value bench_settings(const BenchOptions&,const BenchPaths&,const umr::Value& task);
std::vector<std::string> bench_sequences(const BenchOptions&,const BenchPaths&,umr::Value& entries);
std::string bench_label(std::string sequence);
bool claim_bench_clip(const std::filesystem::path&,const std::string&);
} // namespace htmr::emr::dexterous
