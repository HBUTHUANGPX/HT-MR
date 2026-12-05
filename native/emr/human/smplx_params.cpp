#include "source_path.hpp"
#include "smplx.hpp"
#include "numeric.hpp"
#include "umr/unicode.hpp"
#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstdlib>
#include <regex>
#include <stdexcept>
namespace htmr::emr {
namespace {
const umr::Array* find(const umr::Cache&c,const std::string&key){for(const auto&[k,a]:c)if(k==key)return &a;return nullptr;}
const umr::Array& field(const umr::Cache&c,const std::string&key){auto*a=find(c,key);if(!a)throw umr::Error("KeyError","SMPL-X missing field: "+key);return *a;}
size_t size(const umr::Array&a){return a.itemsize?a.nbytes/a.itemsize:0;}
// contiguous_array preserves storage order. NumPy reshape/astype here consume C order.
umr::Array c_order(umr::Array a){a.fortran=false;return umr::contiguous_array(a);}
std::string quoted(const std::string& s,bool bytes){
 const char quote=s.find('\'')!=std::string::npos&&s.find('"')==std::string::npos?'"':'\'';
 std::string out=bytes?"b":"";out+=quote;
 const char* hex="0123456789abcdef";
 for(unsigned char c:s){
  if(c==quote||c=='\\'){out+='\\';out+=char(c);}
  else if(c=='\n')out+="\\n";else if(c=='\r')out+="\\r";else if(c=='\t')out+="\\t";
  else if(c<32||c==127||(bytes&&c>=128)){out+="\\x";out+=hex[c>>4];out+=hex[c&15];}
  else out+=char(c);
 }
 out+=quote;return out;
}
std::string element_text(const umr::Array& a,size_t i){
 auto v=a;v.data+=i*a.itemsize;v.nbytes=a.itemsize;v.shape.clear();v.strides.clear();
 return umr::unicode_scalar_text(v);
}
// Match str(ndarray) at the metadata boundary, not ndarray.item()/bytes.decode().
// Complex/structured arrays and arbitrary pretty-printed numeric arrays remain
// explicitly unsupported; do not quietly turn them into valid model/up names.
std::string numpy_text(const umr::Array& a){
 const char kind=a.dtype.at(1);
 if(!a.shape.empty()){
  if(size(a)==0)return "[]";
  if(a.shape.size()!=1||(kind!='U'&&kind!='S'))throw umr::Error("NotImplementedError","SMPL-X metadata array representation unsupported");
  std::string out="[";
  for(size_t i=0;i<size(a);++i){if(i)out+=' ';out+=quoted(element_text(a,i),kind=='S');}
  if(out.size()+1>75)throw umr::Error("NotImplementedError","SMPL-X wrapped metadata array representation unsupported");
  return out+"]";
 }
 if(kind=='U')return element_text(a,0);
 if(kind=='S')return "np.bytes_("+quoted(element_text(a,0),true)+")";
 if(kind=='b')return detail::numeric_value(a)!=0?"True":"False";
 // Integers must not pass through double (uint64 metadata can exceed 2^53).
 if(kind=='i'||kind=='u'){
  const bool swap=(a.dtype[0]=='>'&&std::endian::native==std::endian::little)||(a.dtype[0]=='<'&&std::endian::native==std::endian::big);
  if(kind=='u'&&a.itemsize==8)return std::to_string(detail::numeric_bytes<uint64_t>(a.data,swap));
  if(kind=='i'&&a.itemsize==8)return std::to_string(detail::numeric_bytes<int64_t>(a.data,swap));
  return std::to_string(static_cast<int64_t>(detail::numeric_value(a)));
 }
 if(kind=='f'){
  if(a.itemsize!=4&&a.itemsize!=8)throw umr::Error("NotImplementedError","SMPL-X floating metadata representation unsupported");
  double v=detail::numeric_value(a);if(std::isnan(v))return "nan";if(std::isinf(v))return v<0?"-inf":"inf";
  char buffer[64];const auto format=(v==0.||(std::abs(v)>=1e-4&&std::abs(v)<1e16))?std::chars_format::fixed:std::chars_format::scientific;
  auto result=a.itemsize==4?std::to_chars(buffer,buffer+64,static_cast<float>(v),format):std::to_chars(buffer,buffer+64,v,format);
  if(result.ec!=std::errc{})throw umr::Error("ValueError","SMPL-X scalar formatting failed");
  std::string s(buffer,result.ptr);if(s.find_first_of(".eE")==std::string::npos)s+=".0";return s;
 }
 throw umr::Error("NotImplementedError","SMPL-X metadata dtype unsupported: "+a.dtype);
}
std::string text(const umr::Cache&c,const std::string&key,const std::string&fallback){auto*a=find(c,key);return a?numpy_text(*a):fallback;}
double scalar(const umr::Cache&c,const std::string&key,double fallback){
 auto*a=find(c,key);if(!a)return fallback;
 if(!a->shape.empty())throw umr::Error("TypeError","only 0-dimensional arrays can be converted to Python scalars");
 if(a->dtype[1]=='S'||a->dtype[1]=='U'){
  auto s=element_text(*a,0);
  const auto begin=s.find_first_not_of(" \t\n\r\f\v"),last=s.find_last_not_of(" \t\n\r\f\v");
  s=begin==std::string::npos?std::string{}:s.substr(begin,last-begin+1);
  for(size_t i=0;i<s.size();++i)if(s[i]=='_'&&(i==0||i+1==s.size()||s[i-1]<'0'||s[i-1]>'9'||s[i+1]<'0'||s[i+1]>'9'))
    throw umr::Error("ValueError","could not convert string to float: "+key);
  s.erase(std::remove(s.begin(),s.end(),'_'),s.end());
  static const std::regex decimal(R"(^[+-]?(([0-9]+(\.[0-9]*)?|\.[0-9]+)([eE][+-]?[0-9]+)?|inf(inity)?|nan)$)",std::regex::icase);
  if(!std::regex_match(s,decimal))throw umr::Error("ValueError","could not convert string to float: "+key);
  char*end=nullptr;const double v=std::strtod(s.c_str(),&end);
  if(end==s.c_str())throw umr::Error("ValueError","could not convert string to float: "+key);
  while(*end&&std::isspace(static_cast<unsigned char>(*end)))++end;
  if(end!=s.data()+s.size())throw umr::Error("ValueError","could not convert string to float: "+key);
  return v;
 }
 return detail::numeric_value(*a);
}
bool truth(const umr::Array&a){
 if(size(a)!=1)throw umr::Error("ValueError","the truth value of an empty or multielement array is ambiguous");
 if(a.dtype[1]=='U'||a.dtype[1]=='S')return !element_text(a,0).empty();
 return detail::numeric_value(a)!=0.;
}
void copy(const umr::Array&a,double*dst,size_t count){if(size(a)!=count)throw std::invalid_argument("SMPL-X array shape mismatch");for(size_t i=0;i<count;++i)dst[i]=detail::numeric_value(a,i);}
}
const std::vector<std::string>& smplx_joint_names(){static const auto names=[](){std::vector<std::string> v{"pelvis","left_hip","right_hip","spine1","left_knee","right_knee","spine2","left_ankle","right_ankle","spine3","left_foot","right_foot","neck","left_collar","right_collar","head","left_shoulder","right_shoulder","left_elbow","right_elbow","left_wrist","right_wrist","jaw","left_eye_smplhf","right_eye_smplhf"};for(const std::string side:{"left","right"})for(const std::string finger:{"index","middle","pinky","ring","thumb"})for(int k=1;k<=3;++k)v.push_back(side+"_"+finger+std::to_string(k));return v;}();return names;}
SmplxParams read_smplx_npz(const std::filesystem::path&path,std::optional<bool>hand_mean,const std::filesystem::path&data_root,const std::filesystem::path&repository_root){
 auto c=umr::load_cache(path);for(auto&[k,a]:c)a=c_order(a);
 SmplxParams out;size_t n=0;
 if(auto*a=find(c,"poses")){
  if(a->shape.empty())throw umr::Error("TypeError","len() of unsized object");
  if(!a->shape[0])throw std::invalid_argument("SMPL-X poses need a nonempty frame dimension");n=a->shape[0];
  if(size(*a)!=n*165&&size(*a)!=n*156)throw std::invalid_argument("SMPL-X poses require 55 or 52 joints");
  const size_t joints=size(*a)/n/3;out.poses=decltype(out.poses)::Zero(n,165);
  for(size_t t=0;t<n;++t)for(size_t j=0;j<joints;++j)for(size_t axis=0;axis<3;++axis){const auto dst=joints==52&&j>=22?j+3:j;out.poses(t,dst*3+axis)=detail::numeric_value(*a,(t*joints+j)*3+axis);}
 }else{
  if(!find(c,"root_orient")||!find(c,"pose_body"))throw umr::Error("KeyError","neither poses nor root_orient + pose_body");
  const auto&root=field(c,"root_orient");if(root.shape.empty())throw umr::Error("TypeError","len() of unsized object");n=root.shape[0];
  const auto&body=field(c,"pose_body");if(root.shape.size()>2||(root.shape.back()!=1&&root.shape.back()!=3)||size(body)!=n*63)throw std::invalid_argument("SMPL-X split pose dimensions");
  out.poses=decltype(out.poses)::Zero(n,165);
  for(size_t t=0;t<n;++t){for(size_t k=0;k<3;++k)out.poses(t,k)=detail::numeric_value(root,(root.shape.size()==1?0:t*root.shape.back())+(root.shape.back()==1?0:k));for(size_t k=0;k<63;++k)out.poses(t,3+k)=detail::numeric_value(body,t*63+k);}
  if(auto*hands=find(c,"pose_hand")){if(size(*hands)!=n*90)throw std::invalid_argument("SMPL-X hand pose dimensions");for(size_t t=0;t<n;++t)for(size_t k=0;k<90;++k)out.poses(t,75+k)=detail::numeric_value(*hands,t*90+k);}
 }
 // Keep the original evaluation order, including which malformed field wins.
 if(text(c,"output_up","z")!="z")throw std::invalid_argument("SMPL-X only supports z-up input");
 out.fps=find(c,"fps")?scalar(c,"fps",30.):scalar(c,"mocap_frame_rate",30.);
 const auto&trans=field(c,"trans");Eigen::VectorXd translation(size(trans));copy(trans,translation.data(),size(trans));
 const double offset=scalar(c,"ground_offset_z",0.);
 out.flat_hand_mean=hand_mean?*hand_mean:(find(c,"flat_hand_mean")?truth(*find(c,"flat_hand_mean")):false);
 out.meta.set("format",umr::Value::string("amass_npz"));out.meta.set("ground",umr::Value::string("data"));out.meta.set("ground_offset_z",umr::Value::floating(offset));
 auto [source,source_root]=human_source_path(path,data_root,repository_root);
 out.meta.set("source",umr::Value::string(source));out.meta.set("source_root",umr::Value::string(source_root));
 if(find(c,"source_file"))out.meta.set("converted_from",umr::Value::string(text(c,"source_file","")));
 if(find(c,"converter")){
  umr::Value tool=umr::Value::string("unknown");std::optional<umr::Value> decoded;
  // The original catches JSONDecodeError only; valid non-object JSON raises.
  const auto source=text(c,"converter","");
  try{decoded=umr::parse_json(source);}catch(const umr::Error& e){if(e.category!="JSONDecodeError")throw;}
  if(decoded){if(decoded->kind!=umr::Value::Kind::Object)throw umr::Error("AttributeError","converter JSON value has no get method");if(auto*p=decoded->find("tool"))tool=*p;}
  out.meta.set("converter",tool);
 }
 // SMPLXParams constructor converts betas and validates reshaped translations.
 out.gender=text(c,"gender","neutral");
 if(size(trans)%3)throw std::invalid_argument("SMPL-X translation reshape dimensions");
 if(auto*a=find(c,"betas")){out.betas.resize(size(*a));copy(*a,out.betas.data(),size(*a));}else out.betas=Eigen::VectorXd::Zero(10);
 if(size(trans)!=n*3)throw std::invalid_argument("SMPL-X translation frame count");
 out.translation.resize(n,3);if(translation.size())std::copy(translation.data(),translation.data()+translation.size(),out.translation.data());
 std::transform(out.gender.begin(),out.gender.end(),out.gender.begin(),[](unsigned char ch){return std::tolower(ch);});
 return out;
}
}
