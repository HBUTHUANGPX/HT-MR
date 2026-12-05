#pragma once
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
namespace htmr::emr {
// Match original paths.relative_to_root: preserve safe spelled symlink paths.
inline std::optional<std::string> human_relative_to_root(
    const std::filesystem::path& path, const std::filesystem::path& root) {
 namespace fs=std::filesystem;
 auto inside=[](const fs::path& p,const fs::path& r)->std::optional<std::string>{
  auto rel=p.lexically_relative(r);
  if(rel.empty()||*rel.begin()=="..")return std::nullopt;
  return rel.generic_string();
 };
 auto raw_absolute=[](const fs::path& p){return p.is_absolute()?p:(fs::current_path()/p);};
 auto spelled=[&](const fs::path& p){return raw_absolute(p).lexically_normal();};
 auto resolved=[&](const fs::path& input){
  fs::path current=input.is_absolute()?input.root_path():fs::current_path();
  for(auto it=input.begin();it!=input.end();++it){
   const auto part=it->string();
   if(part.empty()||part==input.root_name().string()||part=="/")continue;
   if(part==".")continue;
   if(part=="..")current=current.parent_path();else current/=*it;
   std::error_code ec;
   if(fs::exists(current,ec)||fs::is_symlink(current,ec)){
    auto canonical=fs::canonical(current,ec);
    if(!ec)current=canonical;
   }
  }
  return current.lexically_normal();
 };
 auto safe=[&](const fs::path& p){
  for(const auto& part:p)if(part=="..")
   return resolved(spelled(p))==resolved(p);
  return true;
 };
 if(auto rel=inside(spelled(path),spelled(root));rel&&safe(path)&&safe(root))return rel;
 return inside(resolved(raw_absolute(path)),resolved(raw_absolute(root)));
}
inline std::pair<std::string,std::string> human_source_path(
    const std::filesystem::path& path,const std::filesystem::path& data_root,
    const std::filesystem::path& repository_root) {
 if(!data_root.empty())if(auto rel=human_relative_to_root(path,data_root))return {*rel,"data"};
 if(!repository_root.empty())if(auto rel=human_relative_to_root(path,repository_root))return {*rel,"repo"};
 return {path.filename().string(),"unknown"};
}
}
