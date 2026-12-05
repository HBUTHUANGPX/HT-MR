#include "cli_options.hpp"
#include <fstream>
#include <iostream>
#include <chrono>
int main(){try{
 using namespace htmr::emr;auto o=parse_cli_options({"--motion","dance.npz","walk.npz","--no-self-collision","--no-floor","--devices","2","--bucket","128","--max-frames","-2","--robot","unitree_g1"});
 if(o.motion.size()!=2||o.runner.self_collision||o.runner.floor!=false||o.devices!=2||o.bucket!=128||o.max_frames!=-2)throw std::runtime_error("CLI values");
 if(!parse_cli_options({"--help"}).help||!parse_cli_options({"--no-self-collision","--self-collision"}).runner.self_collision)throw std::runtime_error("CLI bool flags");
 auto roots=parse_cli_options({"--assets","/opt/inputs/assets","--config-root","/opt/inputs/configs/emr"});if(roots.runner.assets_root!="/opt/inputs/assets"||roots.runner.config_root!="/opt/inputs/configs/emr")throw std::runtime_error("explicit runtime roots");
 int rejected=0;for(auto args:std::vector<std::vector<std::string>>{{"--devices","0"},{"--bucket","0"},{"--robot"},{"--unknown"},{"--devices","2x"}})try{parse_cli_options(args);}catch(const std::exception&){++rejected;}if(rejected!=5)throw std::runtime_error("bad flags not rejected");
 auto tmp=std::filesystem::temp_directory_path()/("htmr-cli-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
 struct Cleanup{std::filesystem::path path;~Cleanup(){std::error_code ec;std::filesystem::remove_all(path,ec);}}cleanup{tmp};
 auto data=tmp/"data";auto clips=data/"datasets/locomotion/clips";std::filesystem::create_directories(clips);for(auto name:{"z.npz","a.npz","conversion_summary.npz","other.txt"})std::ofstream(clips/name)<<"test";
 auto distribution=tmp/"relocated";std::filesystem::create_directories(distribution/"bin");std::filesystem::create_directories(distribution/"share/htmr/configs/emr");
 if(cli_repository_root(distribution/"bin/htmr-emr-retarget",tmp/"source")!=distribution/"share/htmr")throw std::runtime_error("relocated executable did not select installed config root");
 if(cli_repository_root(tmp/"source-build/bin/htmr-emr-retarget",tmp/"source")!=tmp/"source")throw std::runtime_error("source fallback changed");
 auto files=resolve_motion_inputs({"clips"},tmp,data);if(files.size()!=2||files[0].filename()!="a.npz"||files[1].filename()!="z.npz")throw std::runtime_error("input directory ordering/filter");
 auto names=output_clip_names(files,{"s1/apple_lift.npz"});if(names!=std::vector<std::string>{"a","z","grab_s1_apple_lift"})throw std::runtime_error("clip naming");
 bool duplicate=false;try{output_clip_names({"one/a.npz","two/a.npz"},{});}catch(const std::exception&){duplicate=true;}if(!duplicate)throw std::runtime_error("output collision");
 std::filesystem::create_directories(tmp/"empty");if(!resolve_motion_inputs({"empty"},tmp,data).empty())throw std::runtime_error("empty directory");
 std::cout<<"CLI flags, task paths, ordering and output collisions verified\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
