#include "emr/profiling.hpp"
#include "result.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include <cstring>
#include <array>
#include <cstdint>
#include <algorithm>
namespace htmr::emr {
namespace {
void relative(const umr::Value& v,const std::string& path="meta") {
 using K=umr::Value::Kind;
 if(v.kind==K::Object)for(const auto&[k,x]:v.entries)relative(x,path+"."+k);
 if(v.kind==K::Array)for(std::size_t i=0;i<v.items.size();++i)relative(v.items[i],path+"["+std::to_string(i)+"]");
 if(v.kind==K::String){const auto&s=v.text;if((!s.empty()&&s[0]=='/')||(s.size()>2&&s[1]==':'&&(s[2]=='/'||s[2]=='\\')))throw std::invalid_argument(path+" is an absolute path; store it relative to a root");}
}
std::string json_ascii(const umr::Value &v, int indent, int depth=0) {
  // Match json.dumps(..., sort_keys=True): default separators and ASCII escapes.
  if (v.kind == umr::Value::Kind::Array) {
    std::string out = "[";
    for (auto &item : v.items) {
      if (out.size() > 1)
        out += indent < 0 ? ", " : ",";
      if (indent >= 0) out += "\n" + std::string((depth+1)*indent, ' ');
      out += json_ascii(item, indent, depth+1);
    }
    if (indent >= 0 && !v.items.empty()) out += "\n" + std::string(depth*indent, ' ');
    return out + "]";
  }
  if (v.kind == umr::Value::Kind::Object) {
    auto entries = v.entries;
    std::sort(entries.begin(), entries.end(),
              [](auto &a, auto &b) { return a.first < b.first; });
    std::string out = "{";
    for (auto &[k, value] : entries) {
      if (out.size() > 1)
        out += indent < 0 ? ", " : ",";
      if (indent >= 0) out += "\n" + std::string((depth+1)*indent, ' ');
      out += json_ascii(umr::Value::string(k), indent) + ": " + json_ascii(value, indent, depth+1);
    }
    if (indent >= 0 && !entries.empty()) out += "\n" + std::string(depth*indent, ' ');
    return out + "}";
  }
  if (v.kind != umr::Value::Kind::String)
    return v.json();
  const auto& quoted = v.text;
  std::string out = "\"";
  auto escaped = [&](uint32_t cp) {
    const char *hex = "0123456789abcdef";
    out += "\\u";

    for (int shift = 12; shift >= 0; shift -= 4)
      out += hex[(cp >> shift) & 15];
  };
  for (size_t i = 0; i < quoted.size();) {
    unsigned char c = quoted[i++];
    // Python uses short escapes for these controls, unlike Value::json().
    switch (c) {
    case '"': out += "\\\""; continue;
    case '\\': out += "\\\\"; continue;
    case '\b': out += "\\b"; continue;
    case '\f': out += "\\f"; continue;
    case '\n': out += "\\n"; continue;
    case '\r': out += "\\r"; continue;
    case '\t': out += "\\t"; continue;
    }
    if (c < 32) { escaped(c); continue; }
    if (c == 127) { escaped(c); continue; }
    if (c < 128) {
      out += char(c);
      continue;
    }
    int n = c >= 240 ? 3 : c >= 224 ? 2 : 1;
    uint32_t cp = c & ((1 << (6 - n)) - 1);
    for (int j = 0; j < n; ++j)
      cp = (cp << 6) | (static_cast<unsigned char>(quoted.at(i++)) & 63);
    if (cp <= 0xffff)
      escaped(cp);
    else {
      cp -= 0x10000;
      escaped(0xd800 + (cp >> 10));
      escaped(0xdc00 + (cp & 1023));
    }
  }
  return out + '"';
}

umr::Array matrix(const Eigen::MatrixXd& m){std::vector<std::byte>b(m.size()*sizeof(double));for(Eigen::Index r=0;r<m.rows();++r)for(Eigen::Index c=0;c<m.cols();++c){double x=m(r,c);std::memcpy(b.data()+(r*m.cols()+c)*8,&x,8);}return umr::make_array("<f8",{static_cast<size_t>(m.rows()),static_cast<size_t>(m.cols())},false,std::move(b));}
template<class T> double scalar_bytes(const std::byte* p,bool swap){std::array<std::byte,sizeof(T)> bytes;std::memcpy(bytes.data(),p,sizeof(T));if(swap)std::reverse(bytes.begin(),bytes.end());T value;std::memcpy(&value,bytes.data(),sizeof(T));return static_cast<double>(value);}
double number(const umr::Array&a,std::size_t i){const auto&d=a.dtype;const auto*p=a.data+i*a.itemsize;const bool swap=d[0]=='>';const char kind=d.size()>1?d[1]:'?';
 if(kind=='f'&&a.itemsize==8)return scalar_bytes<double>(p,swap);if(kind=='f'&&a.itemsize==4)return scalar_bytes<float>(p,swap);
 if(kind=='i'){switch(a.itemsize){case 1:return scalar_bytes<int8_t>(p,false);case 2:return scalar_bytes<int16_t>(p,swap);case 4:return scalar_bytes<int32_t>(p,swap);case 8:return scalar_bytes<int64_t>(p,swap);}}
 if(kind=='u'||kind=='b'){switch(a.itemsize){case 1:return scalar_bytes<uint8_t>(p,false);case 2:return scalar_bytes<uint16_t>(p,swap);case 4:return scalar_bytes<uint32_t>(p,swap);case 8:return scalar_bytes<uint64_t>(p,swap);}}
 throw std::invalid_argument("unsupported EMR numeric dtype: "+d);
}
const umr::Array& field(const umr::Cache& c,const std::string& k){for(auto&[n,a]:c)if(n==k)return a;throw std::invalid_argument("missing EMR result field: "+k);}
}
std::string result_json(const umr::Value& value, int indent) {
 if (indent < -1) throw std::invalid_argument("JSON indent must be -1 or nonnegative");
 return json_ascii(value, indent);
}
void LocomotionResult::save(const std::filesystem::path& path) const {
 HTMR_PROFILE_SCOPE("save");
 relative(meta);
 if(q.cols()<7)throw std::invalid_argument("EMR q requires at least seven columns");
 auto metadata=umr::Value::object();metadata.set("robot",umr::Value::string(robot));metadata.set("root_link",umr::Value::string(root_link));metadata.set("timing",timing);for(auto&[k,v]:meta.entries)metadata.set(k,v);
 std::vector<std::byte> fps_bytes(8);std::memcpy(fps_bytes.data(),&fps,8);
 umr::Cache arrays{{"q",matrix(q)},{"fps",umr::make_array("<f8",{},false,std::move(fps_bytes))},{"joint_names",umr::unicode_strings(joint_names)},{"root_link",umr::unicode_scalar(root_link)},{"root_pos",matrix(q.leftCols(3))},{"root_quat_wxyz",matrix(q.middleCols(3,4))},{"dof_pos",matrix(q.rightCols(q.cols()-7))},{"meta_json",umr::unicode_scalar(result_json(metadata))}};
 auto destination=path;if(destination.extension()!=".npz")destination+=".npz";
 if(!path.parent_path().empty())std::filesystem::create_directories(path.parent_path());
 umr::save_result_npz(destination,arrays,false);
}
LocomotionResult LocomotionResult::load(const std::filesystem::path& path){
 auto arrays=umr::load_cache(path);LocomotionResult r;
 auto a=umr::contiguous_array(field(arrays,"q"));if(a.shape.size()!=2)throw std::invalid_argument("EMR q must be float64 matrix");
 r.q.resize(a.shape[0],a.shape[1]);for(size_t i=0;i<a.shape[0];++i)for(size_t j=0;j<a.shape[1];++j)r.q(i,j)=number(a,i*a.shape[1]+j);
 const auto&f=field(arrays,"fps");if(f.nbytes!=f.itemsize)throw std::invalid_argument("EMR fps must be scalar");r.fps=number(f,0);
 r.root_link=umr::unicode_scalar_text(field(arrays,"root_link"));
 const auto&names=field(arrays,"joint_names");if(names.shape.size()!=1)throw std::invalid_argument("joint names must be vector");
 for(size_t i=0;i<names.shape[0];++i){auto one=names;one.shape={};one.data=names.data+i*names.itemsize;one.nbytes=names.itemsize;one.strides={};r.joint_names.push_back(umr::unicode_scalar_text(one));}
 auto meta=umr::parse_json(umr::unicode_scalar_text(field(arrays,"meta_json")));const auto*robot=meta.find("robot");if(!robot)throw std::invalid_argument("missing robot metadata");r.robot=robot->text;
 if(auto*t=meta.find("timing"))r.timing=*t;for(auto&[k,v]:meta.entries)if(k!="robot"&&k!="root_link"&&k!="timing")r.meta.set(k,v);
 return r;
}
}
