#include "test_support.hpp"
namespace fs = std::filesystem;
using namespace htmr::emr::vis_test;
int main(int argc,char** argv) try {
 check(argc==2,"usage: test_cli BINARY");
 for(auto command:{"locomotion","hoi"}) {
  auto r=run({argv[1],"visualize",command,"--help"},{},{},30);
  check(r.code==0&&r.out.find("--result")!=std::string::npos&&r.out.find("--collision")!=std::string::npos,std::string(command)+" help");
  for(auto args:std::vector<std::vector<std::string>>{{},{"--result","missing.npz","--unknown"},{"--result"}}){std::vector<std::string> a{argv[1],"visualize",command};a.insert(a.end(),args.begin(),args.end());r=run(a,{},{},30);check(r.code!=0&&r.err.find("native view schema")==std::string::npos,std::string(command)+" validation");}
 }
 for(auto command:{"dexterous","dexterous-bimanual","dexterous_bimanual","hoi-compare","hoi_compare"}){auto r=run({argv[1],"visualize",command,"--help"},{},{},30);std::string flag=std::string(command).starts_with("dexterous")?"--run-dir":"--run";check(r.code==0&&r.out.find(flag)!=std::string::npos,std::string(command)+" help");r=run({argv[1],"visualize",command,"--unknown"},{},{},30);check(r.code!=0&&r.err.find("native view schema")==std::string::npos,std::string(command)+" validation");}
 auto source=bytes(fs::path(HTMR_VIS_SOURCE_DIR)/"../cli/emr_native_main.cpp");for(auto s:{"run_view","native view schema","\"view\""})check(source.find(s)==std::string::npos,"legacy view delegation");
 std::cout<<"All visualization entrypoints, aliases and validation passed\n";
 return 0;
} catch(const std::exception& e){return failure(e);}
