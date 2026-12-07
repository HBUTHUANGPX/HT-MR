#include "test_support.hpp"
namespace fs = std::filesystem;
using namespace htmr::emr::vis_test;
int main(int argc,char** argv) try {
 check(argc==3,"usage: test_robot_config_path BINARY BASE");fs::path b=fs::absolute(argv[2]);auto env=json(b/"environment.json");Temp temp;auto root=temp.path,dir=root/"run";fs::create_directories(dir);
 for(auto suffix:{"","_left"})for(auto ext:{".npz",".json"}){std::string name=std::string("s1_fixture")+suffix+ext;fs::copy_file(b/"fixtures/paired"/name,dir/name);}
 for(auto command:{"dexterous","dexterous-bimanual"}){auto invoke=[&](const std::string& kind){auto out=root/command/kind;success({fs::absolute(argv[1]).string(),"visualize",command,"--run-dir",dir.string(),"--clips","s1_fixture","--methods","contact_frax","--grab-root",(b/"inputs/grab-paired").string(),"--mano-dir",(b/"inputs/grab-paired/mano").string(),"--width","80","--height","60","--max-frames","1","--out-dir",out.string()},env,{},90);std::vector<fs::path> videos;for(auto& e:fs::directory_iterator(out))if(e.path().extension()==".mp4")videos.push_back(e.path());check(videos.size()==1,"exactly one output video");return bytes(videos[0]);};
 auto meta=dir/"s1_fixture.json";auto row=json(meta);row["settings"]["robot"]="sharpa_wave";write_json(meta,row);auto named=invoke("named");row["settings"]["robot"]=(fs::path(env.at("EMR_CONFIG_DIR").get<std::string>())/"robots/sharpa_wave.json").string();write_json(meta,row);check(named==invoke("explicit"),"explicit config changed rendered output");}
 return 0;
} catch(const std::exception& e){return failure(e);}
