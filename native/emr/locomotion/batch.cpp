#include "batch.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <map>
#include <stdexcept>
namespace htmr::emr {
std::vector<LocomotionResult> retarget_many(const LocomotionRunner&runner,const std::vector<HumanMotion>&motions,int workers,int bucket){
 if(workers<1)throw std::invalid_argument("devices must be >= 1");
 if(bucket<0)throw std::invalid_argument("bucket must be positive");
 if(!bucket){const auto&v=*runner.config().find("solver")->find("bucket");bucket=v.kind==umr::Value::Kind::Float?static_cast<int>(v.real):std::stoi(v.text);}
 if(bucket<1)throw std::invalid_argument("bucket must be positive");
 if(motions.empty())throw std::invalid_argument("at least one motion required");
 std::vector<std::vector<size_t>> groups;std::map<double,size_t> group_for_fps;
 for(size_t i=0;i<motions.size();++i){
  const auto&m=motions[i];m.validate();
  if(m.human_model!=runner.options().human_model)throw std::invalid_argument("one body model per run");
  if(!m.num_frames())throw std::invalid_argument("empty motion");
  if(!std::isfinite(m.fps)||m.fps<=0)throw std::invalid_argument("finite positive fps required");
  auto[it,inserted]=group_for_fps.try_emplace(m.fps,groups.size());if(inserted)groups.emplace_back();groups[it->second].push_back(i);
 }
 std::vector<LocomotionResult> results(motions.size());
 auto padded_length=[&](size_t length){const size_t b=static_cast<size_t>(bucket);if(length>std::numeric_limits<size_t>::max()-(b-1))throw std::overflow_error("motion padding overflow");return ((length+b-1)/b)*b;};
 for(size_t batch=0;batch<groups.size();++batch){
  const auto&indices=groups[batch];auto settings=runner.settings(motions[indices.front()].fps);
  struct Prepared {std::vector<EngineFrame> frames;int root;};
  std::vector<Prepared> prepared;prepared.reserve(indices.size());size_t frame_count=0,padded_count=0;
  for(auto i:indices){
   auto options=configure_human_frames(motions[i],runner.robot(),runner.config(),runner.robot_config(),settings);
   prepared.push_back({frames_from_human(motions[i],options),options.prepared.root});
   auto&result=results[i];result.robot=runner.options().robot;result.root_link=runner.robot().root_link();result.joint_names=runner.joint_names();result.fps=motions[i].fps;
   if(!options.clip)throw std::logic_error("prepared clip parameters missing");result.meta=runner.metadata(motions[i],*options.clip);
   frame_count+=motions[i].num_frames();padded_count+=padded_length(motions[i].num_frames());
  }
  std::vector<size_t> order(indices.size());for(size_t i=0;i<order.size();++i)order[i]=i;
  std::stable_sort(order.begin(),order.end(),[&](size_t a,size_t b){return prepared[a].frames.size()>prepared[b].frames.size();});
  const size_t width=std::min(static_cast<size_t>(workers),order.size());
  const auto start=std::chrono::steady_clock::now();
  for(size_t base=0;base<order.size();base+=width){
   const auto length=padded_length(prepared[order[base]].frames.size());
   auto solve=[&](size_t index){auto frames=prepared[index].frames;frames.resize(length,frames.back());return retarget_prepared(frames,runner.robot(),settings,prepared[index].root,runner.config()).q;};
   if(width==1){const auto index=order[base];auto q=solve(index);results[indices[index]].q=q.topRows(prepared[index].frames.size());}
   else{
    std::vector<std::future<Eigen::MatrixXd>> jobs;jobs.reserve(width);
    for(size_t slot=0;slot<width;++slot){const auto index=order[base+slot<order.size()?base+slot:base];jobs.push_back(std::async(std::launch::async,[&,index]{return solve(index);}));}
    for(size_t slot=0;slot<width;++slot){auto q=jobs[slot].get();if(base+slot<order.size()){const auto index=order[base+slot];results[indices[index]].q=q.topRows(prepared[index].frames.size());}}
   }
  }
  const double seconds=std::max(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(),1e-12);
  auto timing=umr::Value::object();auto put=[&](const char*key,double value){timing.set(key,umr::Value::floating(value));};
  put("batch_compile_s",0.);put("batch_solve_s",seconds);put("batch_frames",frame_count);put("batch_padded_frames",padded_count);put("batch_fps",frame_count/seconds);put("batch_devices",width);put("batch_index",batch);
  for(auto i:indices)results[i].timing=timing;
 }
 return results;
}
}
