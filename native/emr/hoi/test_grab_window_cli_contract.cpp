#include "cli_test_support.hpp"
namespace fs = std::filesystem;
using namespace htmr::emr::cli_test;
int main(int argc,char** argv){try{
 require(argc==3,"usage: grab_window_cli_contract EXE OUT");fs::path out=argv[2];fs::create_directories(out);
 struct Case{std::string name;std::vector<std::string> args;std::string error;};
 std::vector<Case> cases{
 {"no_input",{"--window-start","1","--window-stop","11"},"choose exactly one raw input"},
 {"missing_stop",{"--grab","absent.npz","--window-start","1"},"raw window requires both"},
 {"missing_start",{"--grab","absent.npz","--window-stop","11"},"raw window requires both"},
 {"empty",{"--grab","absent.npz","--window-start","1","--window-stop","1"},"raw window stop must exceed start"},
 {"negative",{"--grab","absent.npz","--window-start","-1","--window-stop","11"},"invalid nonnegative window index"},
 {"trailing",{"--grab","absent.npz","--window-start","1x","--window-stop","11"},"invalid nonnegative window index"},
 {"multiple_inputs",{"--grab","absent.npz","--humoto","absent","--window-start","1","--window-stop","11"},"choose exactly one raw input"}};
 Json report=Json::array();bool passed=true;for(auto& c:cases){auto cmd=c.args;cmd.insert(cmd.begin(),argv[1]);auto r=run(cmd);auto text=r.out+r.err;write(out/(c.name+".log"),text);report.push_back({{"name",c.name},{"args",c.args},{"exit",r.code},{"expected",c.error},{"output",text}});passed&=r.code!=0&&has(text,c.error);}write_json(out/"results.json",report);require(passed,"invalid window parser contract; see results.json");std::cout<<report.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
