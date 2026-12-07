#include "test_support.hpp"
namespace fs = std::filesystem;
using namespace htmr::emr::setup_test;
void parser_checks(const std::string& binary,const fs::path& root,const Env& env) {
 std::vector<std::string> failures;
 for(std::string command:{"fit-collision-spheres","fit-floor-points","fit-collision-capsules","build-hoi-robot"}) {
  std::vector<std::string> options={"--robot"};if(command!="build-hoi-robot")options.push_back("--out");if(command=="fit-collision-spheres")options.push_back("--name");
  for(auto& option:options)for(std::string flag:{"--help","-h","--write-config"}) {
   auto before=inventory(root);try{invoke({binary,"setup",command,option,flag,"--help"},root,env,2,"missing value for "+option);}catch(const std::exception& e){failures.push_back(command+" "+option+" "+flag+": "+e.what());}
   require(inventory(root)==before,command+": parser failure mutated workspace");
  }
  std::string numeric=command=="fit-floor-points"?"--tol":command=="fit-collision-capsules"?"--pair-tree-distance":"--tree-distance";
  invoke({binary,"setup",command,numeric,"-1","--help"},root,env);
 }
 std::string errors;for(auto& e:failures)errors+=e+"\n";require(failures.empty(),errors);
}
void isolation_checks(const Args& args,const fs::path& root,Env env) {
 auto source=fs::canonical(args.get("--config-root")),assets=fs::canonical(args.get("--assets-root"));require(fs::is_directory(source)&&fs::is_directory(assets),"missing configs/assets");
 auto original=inventory(source);auto configs=root/"configs";copy_tree(source,configs);auto cfg_path=configs/"robots/unitree_g1.json";auto original_config=load(cfg_path);
 auto outside=root/"outside";fs::create_directories(outside);auto sentinel=outside/"sentinel.yml";put(sentinel,"preserve outside sentinel\n");fs::create_directory_symlink(outside,configs/"escape");
 env["EMR_CONFIG_DIR"]=configs.string();env["EMR_ASSETS_DIR"]=assets.string();
 std::vector<std::string> base={fs::absolute(args.get("--native")).string(),"setup","fit-collision-spheres","--robot","unitree_g1"};
 auto call=[&](std::vector<std::string> flags,int code=0,std::string diagnostic=""){auto cmd=base;cmd.insert(cmd.end(),flags.begin(),flags.end());invoke(cmd,root,env,code,diagnostic);};
 for(auto out:{(outside/"new/file.yml").string(),std::string("configs/../outside/new/file.yml"),std::string("configs/escape/sentinel.yml")}){auto before=inventory(root);call({"--write-config","--set-default","--out",out},2,"--write-config needs --out under the package config root");require(inventory(root)==before,"outside-root rejection mutated workspace");}
 base.insert(base.end(),{"--no-floor-points","--body-max-spheres","1","--foot-max-spheres","1"});auto before=inventory(configs);auto out=outside/"allowed.yml";
 call({"--set-default","--name","isolation","--out",out.string()});require(fs::is_regular_file(out)&&fs::file_size(out)>0,"no-write run produced no output");require(inventory(configs)==before,"--set-default alone changed configs");
 out=configs/"robots/collision/isolation.yml";call({"--write-config","--name","isolation","--out",out.string()});auto after=load(cfg_path);
 require(after.value("default_spheres",Json())==original_config.value("default_spheres",Json()),"write-config changed default without set-default");auto entry=after.at("collision_spheres").at("isolation");require(entry.at("source")=="config:robots/collision/isolation.yml","wrong config source");require(entry.at("self_collision").at("pairs").is_array(),"missing generated pair list");
 after["collision_spheres"].erase("isolation");auto expected=original_config;expected["collision_spheres"].erase("isolation");require(after==expected,"write-config changed unrelated fields");
 require(changed(before,inventory(configs))==std::vector<std::string>({"robots/collision/isolation.yml","robots/unitree_g1.json"}),"unexpected config mutations");
 if(!args.get("--pair-helper").empty()){auto before_root=inventory(root);invoke({fs::absolute(args.get("--pair-helper")).string(),cfg_path.string()},root,env);require(inventory(root)==before_root,"pair helper changed files");}
 require(inventory(source)==original,"original config root changed");require(read(sentinel)=="preserve outside sentinel\n","outside sentinel changed");
}
int main(int argc,char**argv){try{Args a(argc,argv);require(!a.get("--native").empty(),"--native required");Workspace w;auto env=environment(w.path);if(a.flags.count("--parser-only"))parser_checks(fs::absolute(a.get("--native")).string(),w.path,env);else{require(!a.get("--config-root").empty()&&!a.get("--assets-root").empty(),"full isolation needs --config-root and --assets-root");isolation_checks(a,w.path,env);}std::cout<<"Setup CLI contracts passed.\n";return 0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
