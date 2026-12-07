#include "cli_options.hpp"
#include <stdexcept>
#include <iostream>
using namespace htmr::emr;
void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
int main(int argc,char**argv){
 if(argc!=2)return 2;
 auto plain=parse_cli_options({});check(!plain.runner.fast&&!plain.runner.fast_steps&&!plain.runner.fast_tol,"default FAST options");
 for(int steps:{1,2}){
  auto parsed=parse_cli_options({"--fast","--fast-steps",std::to_string(steps),"--fast-tol","0.0002"});
  check(parsed.runner.fast&&parsed.runner.fast_steps==steps&&parsed.runner.fast_tol==.0002,"FAST CLI overrides");
  if(fast_solver_available()){
   parsed.runner.repository_root=argv[1];LocomotionRunner runner(parsed.runner);auto s=runner.settings(30.);
   check(s.fast&&s.trajectory.steps==steps&&s.trajectory.qp.eps_abs==.0002,"runner FAST settings");
#ifdef HTMR_EMR_XLA_AVX_GEMM
   check(s.profile==EngineProfile::WholeOfflineLinuxX64,"FAST lost WholeOffline profile");
#endif
  }
 }
 for(const auto&args:std::vector<std::vector<std::string>>{{"--fast-steps","1"},{"--fast-tol",".001"},{"--fast","--fast-steps","0"},{"--fast","--fast-steps","3"},{"--fast","--fast-steps","1.5"},{"--fast","--fast-tol","0"},{"--fast","--fast-tol","-1"},{"--fast","--fast-tol","nan"},{"--fast","--fast-tol","inf"},{"--fast","--fast-tol","1x"},{"--fast","--fast-tol"}}){
  bool rejected=false;try{parse_cli_options(args);}catch(const std::invalid_argument&){rejected=true;}check(rejected,"invalid FAST options accepted");
 }
 RunnerOptions defaults;defaults.repository_root=argv[1];LocomotionRunner default_runner(defaults);auto s=default_runner.settings(30.);check(!s.fast&&s.trajectory.steps==2,"default runner changed");
 // Programmatic callers obey the same FAST-only option contract.
 defaults.fast_steps=1;bool rejected=false;try{LocomotionRunner bad(defaults);}catch(const std::invalid_argument&){rejected=true;}check(rejected,"RunnerOptions bypassed FAST requirement");
 if(!fast_solver_available()){defaults.fast=true;rejected=false;try{LocomotionRunner unavailable(defaults);}catch(const std::runtime_error&){rejected=true;}check(rejected,"unsupported FAST accepted");}
 std::cout<<"FAST-only CLI validation, runner options, WholeOffline selection passed\n";
}
