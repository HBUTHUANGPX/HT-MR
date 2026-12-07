#include "smplx.hpp"
#include "numeric.hpp"
#include "umr/unicode.hpp"
#include <cstring>
#include <iostream>
#include <fstream>
const umr::Array& field(const umr::Cache&c,const std::string&key){for(const auto&[k,a]:c)if(k==key)return a;throw std::runtime_error("missing fixture "+key);}
namespace {
int audit(const std::filesystem::path& root){
 std::ifstream f(root/"manifest.json");
 if(!f)throw std::runtime_error("missing SMPL-X source-golden manifest");
 auto cases=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));
 size_t failures=0,doubles=0,accepted=0,rejected=0,unsupported=0;
 for(const auto& item:cases.items){
  const auto name=item.find("name")->text;const bool strict=item.find("strict_unsupported")->boolean;
  std::optional<bool> override;const auto* o=item.find("override");if(o->kind!=umr::Value::Kind::Null)override=o->boolean;
  std::optional<htmr::emr::SmplxParams> parsed;std::string category,error_message;
  try{parsed=htmr::emr::read_smplx_npz(root/(name+".npz"),override,item.find("data_root")->boolean?root:std::filesystem::path{});}
  catch(const umr::Error& e){category=e.category;error_message=e.what();}
  catch(const std::invalid_argument& e){category="ValueError";error_message=e.what();}
  catch(const std::exception& e){category=std::string("native error: ")+e.what();}
  try{
   if(strict){if(parsed)throw std::runtime_error("unsupported input was silently accepted");
    if(category!=item.find("native_rejection")->text||error_message.find("unsupported")==std::string::npos)throw std::runtime_error("unexpected unsupported-input rejection: "+category+" "+error_message);
    ++unsupported;continue;}
   if(item.find("outcome")->text=="reject"){
    if(parsed||category!=item.find("category")->text)throw std::runtime_error("expected "+item.find("category")->text+", got "+(parsed?"accept":category));
    ++rejected;continue;
   }
   if(!parsed)throw std::runtime_error("source accepted, native "+category);
   auto expected=umr::load_cache(root/(name+"-expected.npz"));
   auto check=[&](const std::string& key,const double* data,size_t count){const auto& a=field(expected,key);
    if(a.nbytes/a.itemsize!=count)throw std::runtime_error(key+" size mismatch");
    for(size_t i=0;i<count;++i){double v=htmr::emr::detail::numeric_value(a,i);++doubles;
     if(std::memcmp(&v,data+i,8))throw std::runtime_error(key+" bit mismatch "+std::to_string(i));}};
   const auto& p=*parsed;
   if(p.poses.cols()!=165||p.translation.cols()!=3||p.translation.rows()!=p.poses.rows())throw std::runtime_error("output shape mismatch");
   check("poses",p.poses.data(),p.poses.size());check("trans",p.translation.data(),p.translation.size());check("betas",p.betas.data(),p.betas.size());check("fps",&p.fps,1);check("floor_z",&p.floor_z,1);
   if(p.gender!=umr::unicode_scalar_text(field(expected,"gender")))throw std::runtime_error("gender: "+p.gender);
   if(p.flat_hand_mean!=bool(htmr::emr::detail::numeric_value(field(expected,"flat_hand_mean"))))throw std::runtime_error("hand mean mismatch");
   if(p.template_vertices.has_value()!=item.find("template")->boolean||p.expression.has_value()!=item.find("expression")->boolean)throw std::runtime_error("NPZ template/expression must follow original loader");
   if(p.meta.json()!=item.find("meta")->json())throw std::runtime_error("metadata: "+p.meta.json());
   ++accepted;
  }catch(const std::exception& e){++failures;std::cerr<<name<<": "<<e.what()<<'\n';}
 }
 std::cout<<"SMPL-X audit: "<<cases.items.size()<<" cases, "<<accepted<<" accepted exact, "<<rejected<<" rejected with matching category, "<<unsupported<<" intentionally unsupported, "<<doubles<<" doubles checked, "<<failures<<" failures\n";
 return failures?1:0;
}
}
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::filesystem::path root=argv[1];
 for(const auto&name:{"full55","flat55","smplh52","split","split_no_hand"}){
  auto p=htmr::emr::read_smplx_npz(root/(std::string(name)+".npz"));auto expected=umr::load_cache(root/(std::string(name)+"-expected.npz"));
  auto check=[&](const std::string&key,const double*data,size_t count){const auto&a=field(expected,key);for(size_t i=0;i<count;++i){double v=htmr::emr::detail::numeric_value(a,i);if(std::memcmp(&v,data+i,8))throw std::runtime_error(std::string(name)+" "+key+" mismatch "+std::to_string(i));}};
  if(p.poses.rows()!=5||p.poses.cols()!=165||p.translation.rows()!=5||p.translation.cols()!=3||p.betas.size()!=10)throw std::runtime_error("parameter shape");
  check("poses",p.poses.data(),p.poses.size());check("trans",p.translation.data(),p.translation.size());check("betas",p.betas.data(),p.betas.size());check("fps",&p.fps,1);
  if(p.gender!=umr::unicode_scalar_text(field(expected,"gender"))||p.flat_hand_mean!=bool(htmr::emr::detail::numeric_value(field(expected,"flat_hand_mean"))))throw std::runtime_error("scalar metadata");
  std::ifstream f(root/(std::string(name)+"-meta.json"));auto meta=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));
  for(const auto&[k,v]:meta.entries){auto*actual=p.meta.find(k);if(!actual||actual->json()!=v.json())throw std::runtime_error("source metadata "+k);}
  auto override=htmr::emr::read_smplx_npz(root/(std::string(name)+".npz"),!p.flat_hand_mean);if(override.flat_hand_mean==p.flat_hand_mean)throw std::runtime_error("hand mean override");
 }
 std::cout<<"five original SMPL-X input branches match bytes and metadata\n";
 return audit(root/"input-audit");
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
