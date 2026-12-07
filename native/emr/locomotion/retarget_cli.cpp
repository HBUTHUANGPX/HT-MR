#include "cli_options.hpp"
#include "retarget_entry.hpp"
#include "batch.hpp"
#include "sanity.hpp"
#include "motion.hpp"
#include "result.hpp"
#ifdef HTMR_EMR_GRAB_AVAILABLE
#include "emr/hoi/grab_body.hpp"
#endif
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif
#include <chrono>
#include <fstream>
#include <iostream>
#include <set>
#include <algorithm>
namespace {
using Clock=std::chrono::steady_clock;using V=umr::Value;
double elapsed(Clock::time_point start){return std::chrono::duration<double>(Clock::now()-start).count();}
void help(){std::cout<<"Native SMPL-X / SOMA / GRAB to humanoid locomotion\n"
 "Usage: htmr-emr-retarget --motion FILE_OR_DIR... [options]\n"
 "  --robot NAME_OR_JSON       default unitree_g1\n"
 "  --grab SEQUENCE...         GRAB full-body input\n"
 "  --grab-root DIR --grab-fps FPS\n"
 "  --config FILE --config-root DIR --assets DIR\n"
 "  --out-dir DIR --body-models DIR\n"
 "  --self-collision | --no-self-collision\n"
 "  --no-floor --spheres NAME\n"
 "  --devices N --bucket N --max-frames N\n"
 "  --fast                    opt-in AVX2/FMA assembly and incremental QP\n"
 "  --fast-steps {1,2}         FAST-only substeps (default: configured value)\n"
 "                            Keep 2 for normal use (G1 default).\n"
 "                            1 is experimental, not quality-validated;\n"
 "                            observed severe degradation on dance3945.\n"
 "  --fast-tol EPS             FAST-only QP absolute tolerance\n"
 "Roots: EMR_ASSETS_DIR, EMR_DATA_DIR, EMR_OUTPUTS_DIR,\n"
 "       EMR_BODY_MODELS_DIR, EMR_GRAB_DIR; HTMR_EMR_ROOT overrides repository root.\n";}
}
int run_locomotion_retarget(int argc,char**argv){try{
 namespace fs=std::filesystem;using namespace htmr::emr;std::vector<std::string> args(argv+1,argv+argc);auto options=parse_cli_options(args);if(options.help){help();return 0;}
 if(options.motion.empty()&&options.grab.empty()){std::cerr<<"nothing to do: pass --motion and/or --grab\n";return 2;}
 std::error_code path_error;
 fs::path executable;
#ifdef __APPLE__
 {
  std::uint32_t sz=0;_NSGetExecutablePath(nullptr,&sz);std::string buf(sz,'\0');
  if(_NSGetExecutablePath(buf.data(),&sz)==0)executable=fs::canonical(buf.c_str(),path_error);
 }
#else
 executable=fs::canonical("/proc/self/exe",path_error);
#endif
 if(path_error||executable.empty())executable=fs::absolute(argv[0]);
 const fs::path repository=environment_root("HTMR_EMR_ROOT",cli_repository_root(executable,fs::current_path()),fs::current_path());options.runner.repository_root=repository;
 const auto data=environment_root("EMR_DATA_DIR","data",repository),outputs=environment_root("EMR_OUTPUTS_DIR","outputs",repository);
 if(options.body_models.empty())options.body_models=environment_root("EMR_BODY_MODELS_DIR",data/"body_models",repository);
 if(options.grab_root.empty())options.grab_root=environment_root("EMR_GRAB_DIR",data/"raw_datasets/dexterous/grab",repository);
 auto files=resolve_motion_inputs(options.motion,repository,data);auto names=output_clip_names(files,options.grab);
 if(names.empty())throw std::invalid_argument("no motion clips found");
#ifndef HTMR_EMR_GRAB_AVAILABLE
 if(!options.grab.empty())throw std::runtime_error("GRAB loading requires the native HOI/body-model build");
#endif
 auto start=Clock::now();std::vector<HumanMotion> motions;motions.reserve(names.size());
 for(const auto&file:files)motions.push_back(load_motion_npz(file,options.body_models,data,repository));
#ifdef HTMR_EMR_GRAB_AVAILABLE
 for(const auto&sequence:options.grab)motions.push_back(hoi::load_grab_body(sequence,options.grab_root,options.grab_fps,options.body_models));
#endif
 if(options.max_frames&&*options.max_frames)for(auto&motion:motions)motion=motion.slice(0,*options.max_frames);
 options.runner.human_model=motions.front().human_model;size_t total_frames=0;
 for(const auto&motion:motions){if(motion.human_model!=options.runner.human_model)throw std::invalid_argument("one body model per run");if(!motion.num_frames())throw std::invalid_argument("empty motion after slicing");total_frames+=motion.num_frames();}
 const double load_s=elapsed(start);std::cout<<"loaded "<<motions.size()<<" clips ("<<total_frames<<" frames) in "<<load_s<<" s\n";
 start=Clock::now();LocomotionRunner runner(options.runner);const double build_s=elapsed(start);
 start=Clock::now();auto results=retarget_many(runner,motions,options.devices,options.bucket.value_or(0));const double retarget_s=elapsed(start);
 fs::path out=options.out_dir.empty()?fs::path("smplx_to_robot")/runner.options().robot:options.out_dir;if(out.is_relative())out=outputs/out;
 V summary=V::object(),clips=V::object();summary.set("robot",V::string(runner.options().robot));summary.set("config",*runner.config().find("path"));summary.set("self_collision",V::logical(options.runner.self_collision));summary.set("floor",*results.front().meta.find("floor_constraint"));summary.set("spheres",*results.front().meta.find("spheres"));summary.set("devices",V::integer(std::to_string(options.devices)));
 summary.set("load_s",V::floating(load_s));summary.set("build_s",V::floating(build_s));summary.set("retarget_wall_s",V::floating(retarget_s));
 if(options.runner.fast){summary.set("fast",V::logical(true)); auto* fs=results.front().meta.find("fast_steps"); auto* ft=results.front().meta.find("fast_tol"); summary.set("fast_steps", fs ? *fs : V::integer(std::to_string(options.runner.fast_steps.value_or(2)))); summary.set("fast_tol", ft ? *ft : V::floating(options.runner.fast_tol.value_or(1e-5)));}
 // Validate all summaries before creating outputs, so a failed clip cannot
 // leave a successful-looking summary for only part of the requested batch.
 for(size_t i=0;i<results.size();++i){const auto&result=results[i];V clip=V::object();clip.set("frames",V::integer(std::to_string(result.q.rows())));clip.set("fps",V::floating(result.fps));clip.set("clip_params",*result.meta.find("clip_params"));clip.set("timing",result.timing);clip.set("sanity",trajectory_sanity(runner,result.q));clips.set(names[i],clip);}
 summary.set("clips",clips);std::set<double> batches;double solve_s=0.,compile_s=0.;for(const auto&result:results){double index=result.timing.find("batch_index")->real;if(batches.insert(index).second){solve_s+=result.timing.find("batch_solve_s")->real;compile_s+=result.timing.find("batch_compile_s")->real;}}
 summary.set("frames",V::integer(std::to_string(total_frames)));summary.set("solve_s",V::floating(solve_s));summary.set("compile_s",V::floating(compile_s));summary.set("solve_fps",V::floating(total_frames/std::max(solve_s,1e-12)));
 fs::create_directories(out);
 if(!options.runner.config.empty()){auto path=options.runner.config;if(!path.is_absolute()&&!fs::exists(path))path=runner.options().config_root/path;if(fs::weakly_canonical(path)!=fs::weakly_canonical(out/"config.json"))fs::copy_file(path,out/"config.json",fs::copy_options::overwrite_existing);}
 for(size_t i=0;i<results.size();++i){results[i].save(out/(names[i]+".npz"));std::cout<<names[i]<<" T="<<results[i].q.rows()<<" nonfinite="<<clips.find(names[i])->find("sanity")->find("nonfinite")->real<<'\n';}
 std::ofstream f(out/"summary.json");if(!f)throw std::runtime_error("cannot write summary.json");f<<result_json(summary,1);if(!f)throw std::runtime_error("failed writing summary.json");
 std::cout<<total_frames<<" frames: solve "<<solve_s<<" s; wrote "<<out.string()<<'\n';return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}

#ifndef HTMR_EMR_CLI_LIBRARY
int main(int argc, char** argv) { return run_locomotion_retarget(argc, argv); }
#endif
