// Replay external short-fixture oracles without a Python runtime or model asset
// in the repository. Each CTest has a unique output directory.
#include "cli.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <set>
#include <stdexcept>
using J = nlohmann::json;
namespace fs = std::filesystem;
void require(bool b, const std::string &why) {
  if (!b) throw std::runtime_error(why);
}
J read(const fs::path &p) { std::ifstream f(p); return J::parse(f); }
void compare(const J &a, const J &b, const std::string &path) {
  if (a.is_number() && b.is_number()) {
    require(std::abs(a.get<double>()-b.get<double>()) <= 1e-4, path+": numeric mismatch");
  } else if (a.is_object() && b.is_object()) {
    require(a.size()==b.size(),path+": object size mismatch");
    for (auto it=a.begin();it!=a.end();++it) {
      require(b.contains(it.key()),path+": missing "+it.key());
      if (it.key()=="wall_s" || it.key()=="fit_s" || it.key()=="output") continue;
      compare(it.value(), b.at(it.key()),path+"/"+it.key());
    }
  } else if (a.is_array() && b.is_array()) {
    require(a.size()==b.size(),path+": list size mismatch");
    for (size_t i=0;i<a.size();++i) compare(a[i],b[i],path+"/"+std::to_string(i));
  } else require(a==b,path+": value mismatch");
}
std::map<std::string,umr::Array> fields(const fs::path &p) {
  std::map<std::string,umr::Array> out;
  for (auto &[k,v]:umr::load_cache(p)) out.emplace(k,v);
  return out;
}
int main(int argc,char **argv) {
 try {
  require(argc==5,"expected MANIFEST CASE OUTPUT CONFIG_DIR");
  auto spec=read(argv[1]).at(argv[2]);
  fs::path out=argv[3],expected=spec.at("oracle").get<std::string>();
  fs::remove_all(out);
  setenv("EMR_CONFIG_DIR",argv[4],1);
  auto args=spec.at("args").get<std::vector<std::string>>();
  args.insert(args.end(),{"--out-dir",out.string()});
  std::vector<char*> pointers; for(auto &s:args)pointers.push_back(s.data());
  require(htmr::emr::data::data_main(pointers.size(),pointers.data())==0,"conversion failed");
  std::set<fs::path> want,got;
  for(auto &e:fs::directory_iterator(expected))want.insert(e.path().filename());
  for(auto &e:fs::directory_iterator(out))got.insert(e.path().filename());
  require(want==got,"output file set mismatch");
  for(auto &name:want) {
    if(name.extension()==".json") {compare(read(expected/name),read(out/name),name.string());continue;}
    auto a=fields(expected/name),b=fields(out/name);
    require(a.size()==b.size(),"NPZ key count");
    for(auto &[key,x]:a) {
      auto &y=b.at(key);std::string label=name.string()+"/"+key;
      require(x.shape==y.shape,label+": shape");
      if(x.dtype.find('U')!=std::string::npos) {
        auto sx=umr::unicode_scalar_text(x),sy=umr::unicode_scalar_text(y);
        if(key=="converter") {
          if (!J::parse(sx).contains("wall_s")) require(x.dtype==y.dtype,label+": Unicode dtype");
          compare(J::parse(sx),J::parse(sy),label);
        }
        else require(sx==sy && x.dtype==y.dtype,label+": string");
      } else {
        require(x.dtype==y.dtype,label+": dtype");
        auto tx=umr::array_tensor(x).to(at::kDouble),ty=umr::array_tensor(y).to(at::kDouble);
        require(at::isfinite(ty).all().item<bool>(),label+": non-finite");
        double error=(tx-ty).abs().max().item<double>();
        if (key=="poses" || key=="root_orient" || key=="pose_body" || key=="trans")
          {
          auto distance=at::linalg_vector_norm((tx-ty).reshape({-1,3}),2,{1});
          error=distance.max().item<double>();
          double mean_tolerance=key=="trans" ? 1e-6 : 0.0001*std::acos(-1.)/180.;
          require(distance.mean().item<double>()<=mean_tolerance,label+": mean physical error");
        }
        double tolerance=key=="poses"||key=="root_orient"||key=="pose_body" ? 0.001*std::acos(-1.)/180. : key=="trans"||key=="ground_offset_z" ? 1e-5 : 1e-4;
        require(error<=tolerance,label+": error "+std::to_string(error));
      }
    }
  }
  std::cout<<argv[2]<<": all files, keys, shapes, numeric dtypes and physical tolerances matched\n";
  return 0;
 } catch(const std::exception&e) {std::cerr<<e.what()<<'\n';return 1;}
}
