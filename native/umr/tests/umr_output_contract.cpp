#include "umr/batch.hpp"
#include "umr/hsi_result.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <fstream>
#include <iostream>
#include <set>
#include <sys/stat.h>

namespace fs = std::filesystem;
using namespace umr;
static void require(bool ok, const char* why) {if(!ok) throw std::runtime_error(why);}
static std::string bytes(const fs::path& p) {std::ifstream f(p,std::ios::binary);return {std::istreambuf_iterator<char>(f),{}};}
int main(int argc,char**argv) try {
 char pattern[]="/tmp/umr-output-contract-XXXXXX";
 auto p=mkdtemp(pattern);require(p,"mkdtemp failed");fs::path root=p;
 struct Cleanup {fs::path p;~Cleanup(){std::error_code ec;fs::remove_all(p,ec);}} cleanup{root};
 require(argc>=2,"mode required");
 if(std::string(argv[1])=="batch") {
  fs::create_directory(root/"motions");
  save_result_npz(root/"motions/a.npz",{{"betas",tensor_array(at::zeros({10},at::kFloat))}},false);
  std::ofstream(root/"config.json")<<R"({"robot":{"name":"contract","xml":"robot.xml","root_body":"root"},"smpl_template":{"source":"manual"},"correspondence":{"slots":"slots.npz"},"retarget":{"smplx_device":"cpu"}})";
  auto batch=parse_json(R"({"batch":{"workers":1,"retarget_gpus":"cpu","persistent_workers":false,"boneseed_preload_templates":false},"retarget":{"decoupled_source_preprocess":false}})");
  batch.find("batch")->set("motion_folder",Value::string((root/"motions").string()));
  batch.find("batch")->set("output_root",Value::string((root/"out").string()));
  std::ofstream(root/"batch.json")<<batch.json();
  std::vector<std::string> cli{"--config",(root/"config.json").string(),"--batch-config",(root/"batch.json").string(),"--dry-run"};
  bool extended=argc>2 && std::string(argv[2])=="extended";
  if(extended)cli.push_back("--extended-summary");
  require(run_batch(parse_batch_arguments(cli,root),root)==0,"batch failed");
  auto summary=parse_json(bytes(root/"out/contract/batch_summary.json"));
  // Frozen from original449a344 humanoid_retarget_pipeline_batch.py:1521.
  std::set<std::string> expected{"robot","motion_folder","patterns","workers","persistent_workers","retarget_cpu_threads","retarget_gpus","decoupled_source_preprocess","source_feature_feeders","source_feature_workers_per_gpu","source_feature_cache_format","stream_chunk_frames","max_inflight_tasks","cache_budget_bytes","cache_reservation_bytes","event_log","results"};
  if(extended)for(auto key:{"source_batch_audit","source_executor","source_in_parent_process","cpu_executor","reference_source_cache"})expected.insert(key);
  std::set<std::string> actual;for(auto&[key,value]:summary.entries)actual.insert(key);
  if(actual!=expected){for(auto& key:actual)if(!expected.contains(key))std::cerr<<"unexpected key: "<<key<<'\n';}
  require(actual==expected,"batch summary schema differs from frozen contract");
 } else {
  auto source=root/"source";fs::create_directory(source);
  write_npy(source/"poses.npy",tensor_array(at::zeros({2,165},at::kFloat)));
  write_npy(source/"trans.npy",tensor_array(at::zeros({2,3},at::kFloat)));
  write_npy(source/"betas.npy",tensor_array(at::zeros({10},at::kFloat)));
  if(argc>2)source=argv[2]; // Optional real GRAIL source, never modified.
  auto file=root/"result.npz";
  auto q=at::tensor({0.,-0.,std::numeric_limits<double>::quiet_NaN(),2.},at::kDouble).reshape({2,2});
  save_result_npz(file,{{"qpos",tensor_array(q)},{"diagnostic",unicode_scalar("remove me")}},true);
  auto config=Value::object();
  patch_hsi_result(file,config,"sequence",source,root/"source");
  auto cold=load_cache(file);require(cold.size()>1,"cold patch missing metadata");
  for(auto& [key,value]:cold)require(key!="diagnostic","cold patch retained extra field");
  auto stamp=fs::file_time_type::clock::now()-std::chrono::hours(24);fs::last_write_time(file,stamp);
  struct stat before{},after{};require(stat(file.c_str(),&before)==0,"stat failed");
  auto original=bytes(file);
  patch_hsi_result(file,config,"sequence",source,root/"source");
  require(stat(file.c_str(),&after)==0,"stat failed");
  require(bytes(file)==original,"hot patch changed NPZ bytes");
  require(fs::last_write_time(file)==stamp,"hot patch rewrote result.npz mtime");
  require(before.st_ino==after.st_ino,"hot patch replaced result.npz inode");
  config=parse_json(R"({"hsi_hoi":{"object":{"floor_y":1.25}}})");
  patch_hsi_result(file,config,"sequence",source,root/"source");
  require(bytes(file)!=original,"changed metadata was not updated");
  auto changed=load_cache(file);bool found=false;
  for(auto&[key,value]:changed){if(key=="noitom_floor_y"){require(array_tensor(value)[0].item<float>()==1.25f,"wrong updated floor");found=true;}if(key=="qpos")require(value.nbytes==4*sizeof(double) && std::memcmp(value.data,q.data_ptr<double>(),value.nbytes)==0,"patch changed qpos bytes");}
  require(found,"updated floor missing");
 }
 std::cout<<argv[1]<<" output contract passed\n";return 0;
} catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
