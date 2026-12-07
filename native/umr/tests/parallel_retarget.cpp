// Offline full-workflow driver. Production solver remains shared unchanged.
#include "umr/arguments.hpp"
#include "umr/retarget.hpp"
#include "umr/profile.hpp"
#include "umr/normal_backend.hpp"
#include "umr/numerics.hpp"
#ifdef UMR_GPU_BATCH
#include "umr/gpu_coordinator.hpp"
#endif
#ifdef UMR_GPU_QDLDL
#include "qdldl_coordinator.hpp"
#endif
#ifdef UMR_GPU_FUSED_V4
#include "refine_api.h"
#include <dlfcn.h>
#include <cstdlib>
#endif
#include <algorithm>
#include <barrier>
#include <chrono>
#include <fstream>
#include <optional>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
using Clock = std::chrono::steady_clock;
static double seconds(Clock::time_point a, Clock::time_point b) {
  return std::chrono::duration<double>(b-a).count();
}
static size_t number(const umr::Value &v, const char *name, size_t fallback) {
  auto *x=v.find(name); return x ? std::stoull(x->text) : fallback;
}
class ProcessBarrier {
public:
  ProcessBarrier(const umr::Value &job, std::chrono::milliseconds timeout)
      : ready_(path(job, "ready_path")), go_(path(job, "go_path")),
        end_(path(job, "end_path")), release_(path(job, "release_path")), timeout_(timeout) {
    if (ready_ == go_ || ready_ == end_ || go_ == end_ || release_ == ready_ || release_ == go_ || release_ == end_)
      throw std::runtime_error("process barrier paths must be distinct");
    for (const auto &marker : {ready_, go_, end_, release_})
      if (std::filesystem::exists(marker))
        throw std::runtime_error("process barrier marker already exists: " +
                                 marker.string());
  }

  void begin() const {
    mark(ready_);
    const auto deadline = Clock::now() + timeout_;
    while (!std::filesystem::exists(go_)) {
      if (Clock::now() >= deadline)
        throw std::runtime_error("timed out waiting for " + go_.string());
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  void end() const {
    mark(end_);
    const auto deadline = Clock::now() + timeout_;
    while (!std::filesystem::exists(release_)) {
      if (Clock::now() >= deadline) throw std::runtime_error("timed out waiting for save release");
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

private:
  static std::filesystem::path path(const umr::Value &job, const char *key) {
    const auto *value = job.find(key);
    if (!value || value->kind != umr::Value::Kind::String || value->text.empty())
      throw std::runtime_error(std::string("missing process barrier ") + key);
    return std::filesystem::weakly_canonical(
        std::filesystem::absolute(value->text));
  }

  static void mark(const std::filesystem::path &marker) {
    // An empty file is the entire marker. The controller owns its lifecycle.
    std::ofstream out(marker);
    out.close();
    if (!out)
      throw std::runtime_error("cannot write process barrier " + marker.string());
  }

  std::filesystem::path ready_, go_, end_, release_;
  std::chrono::milliseconds timeout_;
};
class CpuNormalBackend : public umr::NormalJacobianBackend {
public:
 std::vector<double> compute(const std::vector<double>& ns,const std::vector<double>& js,size_t nv) override {
  std::vector<double> output;
  for(size_t i=0;i<ns.size()/3;++i) {
   const double *n=ns.data()+3*i;
   double a[9]={0.,-n[2],n[1],n[2],0.,-n[0],-n[1],n[0],0.};
   for(auto &x:a)x=-x;
   auto part=umr::matmul({a,3,3,3,1},{js.data()+i*3*nv,3,nv,static_cast<ptrdiff_t>(nv),1});
   output.insert(output.end(),part.begin(),part.end());
  }
  return output;
 }
};
int main(int argc,char **argv) {
 if(argc!=2)return 2;
 std::cout<<"__UMR_PARALLEL_READY__"<<std::endl;
 std::string line;
 std::unique_ptr<umr::NormalJacobianBackend> normal;
 std::string normal_key;
#ifdef UMR_GPU_QDLDL
 std::unique_ptr<umr::QdldlCoordinator> qp_gpu;
#endif
 while(std::getline(std::cin,line)) {
  auto report=umr::Value::object();
  try {
   const auto request=umr::parse_json(line);
   const auto *jobs=request.find("jobs");
   if(!jobs || jobs->items.empty())throw std::runtime_error("empty jobs");
   const size_t workers=number(request,"workers",1);
   if(!workers)throw std::runtime_error("zero workers");
   const auto *b=request.find("backend");const std::string backend=b?b->text:"cpu";
#ifdef UMR_GPU_FUSED_V4
   const char *fused_mode=std::getenv("UMR_GPU_REFINE_MODE");
   const bool fused_enabled=fused_mode&&(std::string(fused_mode)=="replace"||std::string(fused_mode)=="shadow");
   const bool fused_requested=backend=="fused-v4";
   if(fused_enabled&&!fused_requested)throw std::runtime_error("fused v4 runtime requires explicit backend=fused-v4; CPU label would be misleading");
   if(fused_requested&&(!fused_mode||std::string(fused_mode)!="replace"))throw std::runtime_error("fused-v4 benchmark requires UMR_GPU_REFINE_MODE=replace");
   using FusedStatsFn=decltype(&umr_refine_get_stats_v4);
   FusedStatsFn fused_stats=nullptr;
   UmrRefineStatsV4 fused_before{};
#endif
   std::optional<ProcessBarrier> process_barrier;
   for (const auto &job : jobs->items) {
     if (!job.find("id") || !job.find("argv") ||
         job.find("argv")->kind != umr::Value::Kind::Array)
       throw std::runtime_error("jobs require id and argv");
     if (job.find("ready_path") || job.find("go_path") || job.find("end_path")) {
       if (jobs->items.size() != 1 || workers != 1)
         throw std::runtime_error(
             "external process barrier requires one job per request");
       const auto timeout = number(job, "barrier_timeout_ms", 60000);
       if (timeout == 0 || timeout > 300000)
         throw std::runtime_error("barrier_timeout_ms must be within 1..300000");
       process_barrier.emplace(job, std::chrono::milliseconds(timeout));
     }
   }
   std::string key = backend;
   if (auto *c = request.find("cubin")) key += ":" + c->text;
   key += ":" + std::to_string(number(request,"batch_size",workers)) + ":" + std::to_string(number(request,"wait_us",100)) + ":" + std::to_string(number(request,"streams",1));
   const auto initialized=Clock::now();
#ifdef UMR_GPU_FUSED_V4
   if(fused_requested) {
     auto initialize=reinterpret_cast<decltype(&umr_refine_initialize_v4)>(dlsym(RTLD_DEFAULT,"umr_refine_initialize_v4"));
     fused_stats=reinterpret_cast<FusedStatsFn>(dlsym(RTLD_DEFAULT,"umr_refine_get_stats_v4"));
     if(!initialize||!fused_stats)throw std::runtime_error("fused-v4 runtime symbols missing; no CPU fallback");
     auto *cubin=request.find("cubin");const char *environment_cubin=std::getenv("UMR_GPU_REFINE_CUBIN");
     if(!cubin||!environment_cubin||cubin->text!=environment_cubin)throw std::runtime_error("fused-v4 request CUBIN must match explicit runtime CUBIN");
     const char *configured_batch=std::getenv("UMR_GPU_REFINE_BATCH");
     const auto capacity=configured_batch?std::stoull(configured_batch):8;
     if(number(request,"batch_size",workers)!=capacity)throw std::runtime_error("fused-v4 request batch_size differs from fixed runtime capacity");
     if(number(request,"wait_us",10)!=10||number(request,"streams",1)!=1)throw std::runtime_error("fused-v4 currently requires wait_us=10 and streams=1");
     report.set("fused_batch_capacity",umr::Value::integer(std::to_string(capacity)));
     report.set("fused_wait_us",umr::Value::integer("10"));
     if(initialize()!=0||fused_stats(&fused_before,sizeof(fused_before))!=0||fused_before.abi_version!=4)
       throw std::runtime_error("fused-v4 initialization or stats ABI failed");
     report.set("solver_backend",umr::Value::string("fused-v4"));
   }
#endif
   if (key != normal_key) {
   std::unique_ptr<umr::NormalJacobianBackend> replacement;
   if(backend=="cpu-batch")replacement=std::make_unique<CpuNormalBackend>();
#ifdef UMR_GPU_BATCH
   else if(backend=="gpu") {
    auto *cubin=request.find("cubin");if(!cubin)throw std::runtime_error("missing cubin");
    replacement=std::make_unique<umr::GpuNormalCoordinator>(cubin->text,number(request,"batch_size",workers),number(request,"wait_us",100),0,number(request,"streams",1));
   }
#endif
#ifdef UMR_GPU_QDLDL
   else if(backend=="qp-gpu") {
     auto *cubin=request.find("cubin");if(!cubin)throw std::runtime_error("missing cubin");
     auto candidate=std::make_unique<umr::QdldlCoordinator>(cubin->text.c_str(),number(request,"batch_size",workers),number(request,"wait_us",0));
     qp_gpu=std::move(candidate);
   }
#endif
#ifdef UMR_GPU_FUSED_V4
   else if(backend=="fused-v4") { /* normal Jacobian remains CPU; solver is explicit v4 runtime */ }
#endif
   else if(backend!="cpu")throw std::runtime_error("backend unavailable");
#ifdef UMR_GPU_QDLDL
   if (backend!="qp-gpu") qp_gpu.reset();
#endif
   normal = std::move(replacement);
   normal_key = key;
   }
#ifdef UMR_GPU_BATCH
   umr::GpuCoordinatorStats gpu_before;
   if(auto *gpu=dynamic_cast<umr::GpuNormalCoordinator*>(normal.get()))gpu_before=gpu->stats();
#endif
   report.set("backend_initialization_seconds",umr::Value::floating(seconds(initialized,Clock::now())));
#ifdef UMR_GPU_QDLDL
   umr::QdldlCoordinatorStats qp_before;
   if(qp_gpu)qp_before=qp_gpu->stats();
#endif
   auto all=umr::Value::array();
   double pure=0.; const auto wall=Clock::now();
   for(size_t first=0;first<jobs->items.size();first+=workers) {
    const size_t count=std::min(workers,jobs->items.size()-first);
    std::vector<umr::Value> results(count);
    std::mutex state;
    Clock::time_point started{},ended{};
    size_t completed=0;
    std::barrier gate(static_cast<ptrdiff_t>(count),[&]() noexcept { started=Clock::now(); });
    std::barrier finish_gate(static_cast<ptrdiff_t>(count));
    std::vector<std::jthread> threads;
    threads.reserve(count);
    try {
    for(size_t k=0;k<count;++k)threads.emplace_back([&,k] {
     const auto &job=jobs->items[first+k];auto r=umr::Value::object();
     r.set("id",*job.find("id"));
     bool entered=false,finished=false;
     std::ostringstream log;
     auto begin=Clock::now();
     umr::RetargetHooks hooks;
     hooks.on_compute_begin=[&] {
      if (process_barrier)
       process_barrier->begin();
      entered=true;gate.arrive_and_wait();
     };
     hooks.on_compute_end=[&] {
      {
       finished=true;std::lock_guard lock(state);
       if(++completed==count)ended=Clock::now();
      }
      finish_gate.arrive_and_wait();
      if (process_barrier)
       process_barrier->end();
     };
     try {
      std::vector<std::string> cli;
      for(auto &x:job.find("argv")->items)cli.push_back(x.text);
      auto args=umr::parse_retarget_workflow_arguments(cli,argv[1]);
      if(auto *extra=job.find("extra"))for(auto &[key,value]:extra->entries)args.set(key,value);
      if(auto *prepare=args.find("prepare_source_cache_only");prepare && prepare->truth())
        throw std::runtime_error("prepare-only jobs are not retarget benchmark jobs");
      args.set("native_batch_source",umr::Value::logical(true));

      umr::Value profile;
      {umr::ProfileRun run(&profile);umr::NormalBackendScope scope(normal.get());
#ifdef UMR_GPU_QDLDL
       std::unique_ptr<umr::QdldlCallbackScope> qp_scope;
       if(qp_gpu)qp_scope=std::make_unique<umr::QdldlCallbackScope>(*qp_gpu);
#endif
       umr::retarget_smpl_cached(std::move(args),argv[1],log,false,&hooks);}
      if (!entered || !finished) throw std::runtime_error("retarget returned without computation hooks");
      r.set("profile",profile);r.set("code",umr::Value::integer("0"));
     }catch(const std::exception &e) {
      r.set("code",umr::Value::integer("1"));r.set("error",umr::Value::string(e.what()));
      if(!entered)gate.arrive_and_drop();
      if(!finished){{std::lock_guard lock(state);if(++completed==count)ended=Clock::now();}finish_gate.arrive_and_drop();}
     }
     r.set("wall_seconds",umr::Value::floating(seconds(begin,Clock::now())));
     r.set("completion_seconds",umr::Value::floating(seconds(wall,Clock::now())));
     r.set("log",umr::Value::string(log.str()));results[k]=std::move(r);
    });
    } catch (...) {
     // Release workers already waiting if constructing a later thread failed.
     for (size_t missing=threads.size();missing<count;++missing)
      {gate.arrive_and_drop();finish_gate.arrive_and_drop();}
     throw;
    }
    threads.clear();
    if(started!=Clock::time_point{} && ended>=started)pure+=seconds(started,ended);
    for(auto &r:results)all.items.push_back(std::move(r));
   }
   report.set("jobs",all);report.set("wall_seconds",umr::Value::floating(seconds(wall,Clock::now())));
   report.set("pure_batch_seconds",umr::Value::floating(pure));
   report.set("scheduling",umr::Value::string("prepared waves; pure sums wave wall times; no sum of worker times"));
#ifdef UMR_GPU_BATCH
   if(auto *gpu=dynamic_cast<umr::GpuNormalCoordinator*>(normal.get())) {
    auto s=gpu->stats();auto v=umr::Value::object();
    v.set("requests",umr::Value::integer(std::to_string(s.requests-gpu_before.requests)));
    v.set("batches",umr::Value::integer(std::to_string(s.batches-gpu_before.batches)));
    v.set("slots",umr::Value::integer(std::to_string(s.slots-gpu_before.slots)));
    v.set("lifetime_max_requests_per_batch",umr::Value::integer(std::to_string(s.max_requests_per_batch)));
    auto per_requests = umr::Value::array(), per_batches = umr::Value::array();
    for (size_t lane = 0; lane < s.per_stream_requests.size(); ++lane) {
      per_requests.items.push_back(umr::Value::integer(std::to_string(
          s.per_stream_requests[lane] - gpu_before.per_stream_requests.at(lane))));
      per_batches.items.push_back(umr::Value::integer(std::to_string(
          s.per_stream_batches[lane] - gpu_before.per_stream_batches.at(lane))));
    }
    v.set("per_stream_requests", std::move(per_requests));
    v.set("per_stream_batches", std::move(per_batches));
    report.set("gpu",v);
   }
#endif
#ifdef UMR_GPU_QDLDL
   if(qp_gpu) {
    auto counters=qp_gpu->stats();auto stats=umr::Value::object();
    stats.set("requests",umr::Value::integer(std::to_string(counters.requests-qp_before.requests)));
    stats.set("batches",umr::Value::integer(std::to_string(counters.batches-qp_before.batches)));
    stats.set("lifetime_max_batch",umr::Value::integer(std::to_string(counters.max_batch)));
    report.set("qp_gpu",stats);
   }
#endif
#ifdef UMR_GPU_FUSED_V4
   if(fused_requested) {
     UmrRefineStatsV4 after{};
     if(fused_stats(&after,sizeof(after))!=0||after.abi_version!=4)throw std::runtime_error("fused-v4 final stats failed");
     auto stats=umr::Value::object();
     auto delta=[&](const char *name,uint64_t current,uint64_t before){
       if(current<before)throw std::runtime_error("fused-v4 counters regressed");
       stats.set(name,umr::Value::integer(std::to_string(current-before)));return current-before;
     };
     const auto requests=delta("requests",after.requests,fused_before.requests);
     const auto batches=delta("batches",after.batches,fused_before.batches);
     delta("cache_hits",after.cache_hits,fused_before.cache_hits);
     const auto shadow=delta("shadow_requests",after.shadow_requests,fused_before.shadow_requests);
     const auto replaced=delta("replace_requests",after.replace_requests,fused_before.replace_requests);
     const auto failures=delta("failures",after.failures,fused_before.failures);
     stats.set("lifetime_max_batch",umr::Value::integer(std::to_string(after.lifetime_max_batch)));
     report.set("fused_v4",stats);
     if(!requests||!batches||replaced!=requests||shadow||failures)
       throw std::runtime_error("fused-v4 request did not exclusively execute successful GPU replacement work");
   }
#endif
  }catch(const std::exception &e){report.set("error",umr::Value::string(e.what()));}
  std::cout<<"__UMR_PARALLEL_DONE__"<<report.json()<<std::endl;
 }
}
