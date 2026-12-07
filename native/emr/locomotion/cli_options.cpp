#include "cli_options.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <set>
namespace htmr::emr {
namespace {
int integer(const std::string&s){int value;auto result=std::from_chars(s.data(),s.data()+s.size(),value);if(result.ec!=std::errc{}||result.ptr!=s.data()+s.size())throw std::invalid_argument("invalid integer: "+s);return value;}
}
CliOptions parse_cli_options(const std::vector<std::string>&input){
 std::vector<std::string> args;for(const auto&arg:input){auto eq=arg.find('=');if(arg.starts_with("--")&&eq!=std::string::npos){args.push_back(arg.substr(0,eq));args.push_back(arg.substr(eq+1));}else args.push_back(arg);}
 CliOptions options;
 for(size_t i=0;i<args.size();++i){const auto&arg=args[i];auto value=[&](){if(i+1>=args.size()||args[i+1].starts_with("--"))throw std::invalid_argument("missing value for "+arg);return args[++i];};
  if(arg=="--help"||arg=="-h"){options.help=true;return options;}
  else if(arg=="--motion"||arg=="--grab"){auto&values=arg=="--motion"?options.motion:options.grab;values.clear();while(i+1<args.size()&&(!args[i+1].starts_with('-')||args[i+1]=="-"))values.push_back(args[++i]);}
  else if(arg=="--robot")options.runner.robot=value();
  else if(arg=="--config")options.runner.config=value();
  else if(arg=="--config-root")options.runner.config_root=value();
  else if(arg=="--assets")options.runner.assets_root=value();
  else if(arg=="--out-dir")options.out_dir=value();
  else if(arg=="--body-models")options.body_models=value();
  else if(arg=="--grab-root")options.grab_root=value();
  else if(arg=="--spheres")options.runner.spheres=value();
  else if(arg=="--devices")options.devices=integer(value());
  else if(arg=="--bucket")options.bucket=integer(value());
  else if(arg=="--max-frames")options.max_frames=integer(value());
  else if(arg=="--grab-fps"){auto text=value();size_t used=0;options.grab_fps=std::stod(text,&used);if(used!=text.size()||!std::isfinite(options.grab_fps)||options.grab_fps<=0)throw std::invalid_argument("grab-fps must be finite and positive");}
  else if(arg=="--self-collision")options.runner.self_collision=true;
  else if(arg=="--no-self-collision")options.runner.self_collision=false;
  else if(arg=="--no-floor")options.runner.floor=false;
  else if(arg=="--fast")options.runner.fast=true;
  else if(arg=="--fast-steps")options.runner.fast_steps=integer(value());
  else if(arg=="--fast-tol"){auto text=value();size_t used=0;double tol=std::stod(text,&used);if(used!=text.size()||!std::isfinite(tol)||tol<=0.)throw std::invalid_argument("fast-tol must be finite and positive");options.runner.fast_tol=tol;}
  else throw std::invalid_argument("unknown argument: "+arg);
 }
 if(!options.runner.fast&&(options.runner.fast_steps||options.runner.fast_tol))throw std::invalid_argument("--fast-steps and --fast-tol require --fast");
 if(options.runner.fast_steps&&*options.runner.fast_steps!=1&&*options.runner.fast_steps!=2)throw std::invalid_argument("--fast-steps must be 1 or 2");
 if(options.devices<1)throw std::invalid_argument("devices must be >= 1");if(options.bucket&&*options.bucket<1)throw std::invalid_argument("bucket must be positive");return options;
}
std::filesystem::path cli_repository_root(const std::filesystem::path& executable,const std::filesystem::path& source_fallback){
 namespace fs=std::filesystem;const auto installed=executable.parent_path().parent_path()/"share/htmr";
 if(fs::is_directory(installed/"configs/emr"))return installed;
 return source_fallback;
}
std::filesystem::path environment_root(const char*variable,const std::filesystem::path&fallback,const std::filesystem::path&repository){auto*env=std::getenv(variable);std::filesystem::path p=env&&*env?std::filesystem::path(env):fallback;return p.is_absolute()?p:repository/p;}
std::vector<std::filesystem::path> resolve_motion_inputs(const std::vector<std::string>&items,const std::filesystem::path&repository,const std::filesystem::path&data){
 namespace fs=std::filesystem;std::vector<fs::path> files;
 for(const auto&item:items){std::vector<fs::path> candidates{fs::path(item),repository/item,data/item};for(auto top:{"datasets","raw_datasets"})for(auto task:{"locomotion","dexterous","hoi"})candidates.push_back(data/top/task/item);
  auto it=std::find_if(candidates.begin(),candidates.end(),[](const auto&p){return fs::exists(p);});if(it==candidates.end())throw std::invalid_argument("motion not found: "+item);
  std::vector<fs::path> selected;if(fs::is_directory(*it)){for(const auto&entry:fs::directory_iterator(*it))if(entry.is_regular_file()&&entry.path().extension()==".npz")selected.push_back(entry.path());std::sort(selected.begin(),selected.end());}else selected.push_back(*it);
  for(const auto&p:selected)if(p.filename()!="conversion_summary.npz")files.push_back(p);
 }return files;
}
std::vector<std::string> output_clip_names(const std::vector<std::filesystem::path>&files,const std::vector<std::string>&grab){
 std::vector<std::string> names;std::set<std::string> used;auto add=[&](std::string name){if(name.empty()||!used.insert(name).second)throw std::invalid_argument("duplicate or empty output clip name: "+name);names.push_back(std::move(name));};
 for(const auto&file:files)add(file.stem().string());for(auto sequence:grab){std::replace(sequence.begin(),sequence.end(),'/','_');if(sequence.ends_with(".npz"))sequence.resize(sequence.size()-4);add("grab_"+sequence);}return names;
}
}
