#include "bench_thumb.hpp"
#include "bench_thumb_synthetic.hpp"
#include "bench_thumb_solver.hpp"
#include "../human/numeric.hpp"
#include "numpy_profile.hpp"
#include "umr/array.hpp"
#include "umr/npy_header.hpp"
#include "umr/unicode.hpp"
#include "umr/value.hpp"
#include <unzip.h>
#include <algorithm>
#include <bit>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>

namespace htmr::emr {
namespace {
using J = umr::Value;
using namespace bench_thumb_detail;
constexpr size_t file_limit = 16 * 1024 * 1024;
void require(bool ok, const std::string &message) {
  if (!ok) throw std::invalid_argument("thumb map: " + message);
}
const J &field(const J &j, const char *key) {
  auto p = j.find(key); require(p != nullptr, std::string("missing ") + key); return *p;
}
double number(const J &j) {
  require(j.kind == J::Kind::Integer || j.kind == J::Kind::Float,"expected a real number");
  double x = j.kind == J::Kind::Integer ? std::stod(j.text) : j.real;
  require(std::isfinite(x),"nonfinite number"); return x;
}
void domain(HandThumbMap &map, const J &meta) {
  require(meta.kind == J::Kind::Object,"meta must be an object");
  auto lo = meta.find("x_min"), hi = meta.find("x_max");
  require(bool(lo) == bool(hi),"feature domain needs both x_min and x_max");
  if (!lo) return;
  require(lo->kind == J::Kind::Array && hi->kind == J::Kind::Array &&
          lo->items.size() == 12 && hi->items.size() == 12,"feature domain shape");
  map.feature_min = Eigen::VectorXd(12); map.feature_max = Eigen::VectorXd(12);
  for (int i=0;i<12;++i) {
    (*map.feature_min)[i] = number(lo->items[i]);
    (*map.feature_max)[i] = number(hi->items[i]);
    require((*map.feature_min)[i] <= (*map.feature_max)[i],"reversed feature domain");
  }
}
void validate(const HandThumbMap &map, const HandRobotSpec &spec) {
  require(!map.joints.empty() && map.joints == spec.fingers[0].joints,
          "joint_names do not match the robot thumb joint order");
  require(map.A.rows() == int(map.joints.size()) && map.A.cols() == 12 &&
          map.b.size() == map.A.rows() && map.A.allFinite() && map.b.allFinite(),
          "invalid affine shapes or values");
  std::set<std::string> unique(map.joints.begin(),map.joints.end());
  require(unique.size() == map.joints.size(),"duplicate thumb joint");
}
std::string contents(const std::filesystem::path &path) {
  std::ifstream f(path,std::ios::binary);
  require(bool(f),"cannot open " + path.string());
  return {std::istreambuf_iterator<char>(f),{}};
}
// Bound the archive before the shared reader allocates member buffers.
void check_archive(const std::filesystem::path &path) {
  auto z = unzOpen64(path.c_str()); require(z != nullptr,"invalid NPZ archive");
  try {
    int status=unzGoToFirstFile(z); size_t count=0,total=0;
    while (status == UNZ_OK) {
      unz_file_info64 i{};
      require(unzGetCurrentFileInfo64(z,&i,nullptr,0,nullptr,0,nullptr,0)==UNZ_OK,
              "invalid NPZ member");
      require(++count<=64 && i.size_filename<=256 && i.uncompressed_size<=file_limit &&
              i.uncompressed_size<=file_limit-total,"NPZ archive exceeds thumb map bounds");
      std::array<char,257> filename{};
      require(unzGetCurrentFileInfo64(z,&i,filename.data(),filename.size(),nullptr,0,nullptr,0)==UNZ_OK,
              "invalid NPZ member name");
      std::string key(filename.data(),i.size_filename);
      if(key.ends_with(".npy"))key.resize(key.size()-4);
      if(key=="A"||key=="b"||key=="joint_names"||key=="meta") {
        // The general storage reader also supports object arrays. Reject them
        // from the NPY header before it can interpret any pickle payload.
        require(unzOpenCurrentFile(z)==UNZ_OK,"cannot inspect NPY header");
        std::vector<unsigned char> prefix(std::min<uint64_t>(i.uncompressed_size,10012));
        size_t done=0;
        while(done<prefix.size()) {
          int n=unzReadCurrentFile(z,prefix.data()+done,prefix.size()-done);
          if(n<=0)break;
          done+=n;
        }
        unzCloseCurrentFile(z);
        require(done==prefix.size()&&done>=10&&std::memcmp(prefix.data(),"\x93NUMPY",6)==0,
                "expected numeric/string NPY members");
        unsigned major=prefix[6];size_t start=major==1?10:12,length=0;
        require(major>=1&&major<=3&&prefix[7]==0&&done>=start,"unsupported NPY version");
        for(size_t k=8;k<start;++k)length|=size_t(prefix[k])<<(8*(k-8));
        require(length<=10000&&start+length<=done,"invalid NPY header length");
        auto header=umr::parse_npy_header(std::string(reinterpret_cast<const char *>(prefix.data()+start),length));
        require(header.dtype.find('O')==std::string::npos,"object/pickle arrays are not accepted");
      }
      total+=i.uncompressed_size;status=unzGoToNextFile(z);
    }
    require(status==UNZ_END_OF_LIST_OF_FILE,"invalid NPZ directory");
    unzClose(z);
  } catch (...) {unzClose(z);throw;}
}
struct Loaded {HandThumbMap map; J meta=J::object();};
Loaded load_file(const HandRobotSpec &spec, std::filesystem::path path) {
  if (!std::filesystem::is_regular_file(path) && path.extension()!=".npz" &&
      path.extension()!=".json") path+=".npz";
  require(std::filesystem::is_regular_file(path),"file not found: " + path.string());
  require(std::filesystem::file_size(path)<=file_limit,"file exceeds 16 MiB");
  Loaded out;
  if (path.extension()==".json") {
    auto j=umr::parse_json(contents(path));
    const auto &a=field(j,"A"), &b=field(j,"b"), &names=field(j,"joint_names");
    require(a.kind==J::Kind::Array && b.kind==J::Kind::Array && names.kind==J::Kind::Array &&
            a.items.size()==spec.fingers[0].joints.size() && b.items.size()==a.items.size() &&
            names.items.size()==a.items.size(),"invalid JSON affine shapes");
    for (const auto &row:a.items) {
      require(row.kind==J::Kind::Array && row.items.size()==12,"A needs twelve features");
      for (const auto &v:row.items) number(v);
    }
    for (const auto &v:b.items) number(v);
    for (const auto &v:names.items) require(v.kind==J::Kind::String,"joint name must be a string");
    if (auto meta=j.find("meta")) out.meta=*meta;
    // Reuse established JSON loading after checking its permissive parsing.
    out.map=load_hand_thumb_map(path);
  } else {
    check_archive(path);
    auto arrays=umr::load_cache_fields(path,{"A","b","joint_names","meta"});
    auto get=[&](const std::string &key)->umr::Array {
      for (auto &[k,v]:arrays) if(k==key) return umr::contiguous_array(v);
      throw std::invalid_argument("thumb map: missing NPZ field " + key);
    };
    auto a=get("A"),b=get("b"),names=get("joint_names");
    size_t n=spec.fingers[0].joints.size();
    require(a.shape==std::vector<size_t>{n,12} && b.shape==std::vector<size_t>{n} &&
            names.shape==std::vector<size_t>{n},"invalid NPZ affine shapes");
    out.map.A.resize(n,12);out.map.b.resize(n);
    for(size_t i=0;i<n;++i) {
      for(int k=0;k<12;++k) out.map.A(i,k)=detail::numeric_value(a,a.fortran?i+n*k:i*12+k);
      out.map.b[i]=detail::numeric_value(b,i);
      auto one=names; one.shape={};one.strides={};one.nbytes=one.itemsize;
      one.data=names.data+i*names.itemsize;
      out.map.joints.push_back(umr::unicode_scalar_text(one));
    }
    for (auto &[k,v]:arrays) if (k=="meta") {
      require(v.shape.empty(),"meta must be a scalar JSON string");
      out.meta=umr::parse_json(umr::unicode_scalar_text(v));
    }
  }
  domain(out.map,out.meta);validate(out.map,spec);return out;
}
J vector_json(const Eigen::VectorXd &v) {
  J a=J::array();for(int i=0;i<v.size();++i)a.items.push_back(J::floating(v[i]));return a;
}
umr::Array array(const Eigen::MatrixXd &a, bool vector=false) {
  std::vector<std::byte> bytes(a.size()*8);
  for (int i=0;i<a.rows();++i)for(int k=0;k<a.cols();++k) {
    double v=a(i,k);auto p=reinterpret_cast<const std::byte *>(&v);
    std::copy(p,p+8,bytes.begin()+(i*a.cols()+k)*8);
  }
  return umr::make_array(std::endian::native==std::endian::little?"<f8":">f8",
    vector?std::vector<size_t>{size_t(a.rows())}:std::vector<size_t>{size_t(a.rows()),size_t(a.cols())},
    false,std::move(bytes));
}
// This is intentionally a native version key, not the Python source hash.
// FNV-1a checks all geometry inputs/mesh contents; it is not a security hash.
std::string cache_key(const HandRobotSpec &spec) {
  uint64_t hash=14695981039346656037ULL;
  auto add=[&](const std::string &s){for(unsigned char c:s){hash^=c;hash*=1099511628211ULL;}hash^=255;hash*=1099511628211ULL;};
  add("native-synthetic-thumb-v1;episodes=4x5x90;sweeps=8x90;share=.05;ridge=1e-6;trf=200;restarts=8");
  add(spec.name);add(spec.side);add(spec.palm_link);add(contents(spec.urdf));
  std::ostringstream text;text<<std::setprecision(17)<<spec.flexion_sign;
  for(const auto &f:spec.fingers){for(const auto &s:f.segments)add(s);add(f.tip);for(const auto &s:f.joints)add(s);for(const auto &s:f.flexion)add(s);for(const auto &s:f.abduction)add(s);}
  for(const auto &s:spec.palm_keypoints)add(s);
  for(const auto &[k,v]:spec.components){add(k);for(const auto &s:v)add(s);}
  for(const auto &[k,v]:spec.semantic){add(k);add(v);}
  for(const auto *group:{&spec.palm_group,&spec.capsule_segments,&spec.palm_test_segments,&spec.palm_test_exclude}) {
    add(std::to_string(group->size()));for(const auto &name:*group)add(name);
  }
  add(std::to_string(spec.palm_hull_max_planes));
  const auto &p=spec.parameters;
  text<<','<<p.pad_spacing<<','<<p.surface_spacing<<','<<p.palmar_cos<<','<<p.apex_distal_fraction<<','<<p.apex_plateau_tol<<','<<p.belly_radius<<','<<p.centerline_band<<','<<p.capsule_radius_percentile<<','<<p.max_pad_samples<<','<<p.centerline_nodes<<','<<p.seed;
  add(text.str());
  boost::property_tree::ptree doc;boost::property_tree::read_xml(spec.urdf.string(),doc);
  for(const auto &[tag,node]:doc.get_child("robot")) if(tag=="link")
    for(const auto &[kind,n]:node) if(kind=="collision"||kind=="visual")
      if(auto mesh=n.get_child_optional("geometry.mesh")) {
        std::string name=mesh->get<std::string>("<xmlattr>.filename");
        if(name.starts_with("package://")){name=name.substr(10);auto slash=name.find('/');require(slash!=std::string::npos,"bad mesh URI");name=name.substr(slash+1);}
        add(contents(spec.urdf.parent_path()/name));
      }
  std::ostringstream key;key<<"native-v1-"<<std::hex<<std::setw(16)<<std::setfill('0')<<hash;return key.str();
}
Loaded fit(const HandRobotSpec &spec) {
  auto geometry=derive_hand_production_geometry(spec);
  ThumbChain chain(spec,geometry);
  constexpr int episode_rows=4*5*90,sweep_rows=8*90;
  Eigen::MatrixXd x(episode_rows+sweep_rows,12),theta(x.rows(),chain.lower.size());
  Eigen::VectorXd weights(x.rows());int row=0;
  for(int preset=0;preset<4;++preset)for(int seed=0;seed<5;++seed) {
    auto features=synthetic_episode_features(preset,seed,geometry.rest_palm);
    x.middleRows(row,90)=features;theta.middleRows(row,90)=solve_clip(chain,features);
    weights.segment(row,90).setConstant(.95/episode_rows);row+=90;
  }
  for(int seed=0;seed<8;++seed) {
    auto features=synthetic_sweep_features(seed,geometry.rest_palm);
    x.middleRows(row,90)=features;theta.middleRows(row,90)=solve_clip(chain,features);
    weights.segment(row,90).setConstant(.05/sweep_rows);row+=90;
  }
  weights/=weights.sum();
  Eigen::RowVectorXd mx=weights.transpose()*x,mt=weights.transpose()*theta;
  Eigen::MatrixXd xc=x.rowwise()-mx,tc=theta.rowwise()-mt;
  Eigen::MatrixXd weighted=xc.array().colwise()*weights.array();
  Eigen::MatrixXd gram=hand_numpy::matmul(weighted.transpose(),xc);
  gram.diagonal().array()+=1e-6;
  Eigen::MatrixXd rhs=hand_numpy::matmul(weighted.transpose(),tc);
  Loaded out;out.map.joints=spec.fingers[0].joints;out.map.A.resize(theta.cols(),12);
  for(int k=0;k<theta.cols();++k)out.map.A.row(k)=hand_numpy::least_squares(gram,rhs.col(k)).transpose();
  out.map.b=mt.transpose()-out.map.A*mx.transpose();
  out.map.feature_min=x.colwise().minCoeff().transpose();out.map.feature_max=x.colwise().maxCoeff().transpose();
  out.meta.set("source",J::string("native port of extreme_motion_retargeting.human.synthetic"));
  out.meta.set("native_algorithm",J::string("default episodes+sweeps, analytic bounded TRF, weighted ridge"));
  out.meta.set("robot",J::string(spec.name));out.meta.set("num_frames",J::integer(std::to_string(x.rows())));
  out.meta.set("ridge",J::floating(1e-6));out.meta.set("sweep_share",J::floating(.05));
  out.meta.set("x_min",vector_json(*out.map.feature_min));out.meta.set("x_max",vector_json(*out.map.feature_max));
  out.meta.set("theta_min",vector_json(theta.colwise().minCoeff().transpose()));out.meta.set("theta_max",vector_json(theta.colwise().maxCoeff().transpose()));
  validate(out.map,spec);return out;
}
}
HandThumbMap load_bench_thumb_map(const HandRobotSpec &spec,
                                 const std::filesystem::path &path,
                                 const std::filesystem::path &cache_root) {
  if(path.string()!="synthetic") return load_file(spec,path).map;
  require(spec.name=="sharpa_wave"||spec.name=="unitree_dex5","synthetic fitting supports sharpa_wave and unitree_dex5");
  require(spec.side=="right","synthetic fitting requires the right-hand spec (mirror the fitted hand afterward)");
  std::string key=cache_key(spec);
  auto cache=cache_root/"thumb_maps"/("thumb_map_"+spec.name+".npz");
  if(!cache_root.empty()&&std::filesystem::is_regular_file(cache)) {
    try {auto old=load_file(spec,cache);auto k=old.meta.find("cache_key");
      if(k&&k->kind==J::Kind::String&&k->text==key)return old.map;
    } catch(const std::exception &) {} // Corrupt/stale caches are rebuilt.
  }
  auto fitted=fit(spec);fitted.meta.set("cache_key",J::string(key));
  if(!cache_root.empty()) {
    umr::Cache arrays{{"A",array(fitted.map.A)},{"b",array(fitted.map.b,true)},
      {"joint_names",umr::unicode_strings(fitted.map.joints)},
      {"meta",umr::unicode_scalar(fitted.meta.json())}};
    // The storage layer publishes by atomic rename from a unique sibling file.
    umr::publish_result_npz(cache,arrays,false);
  }
  return fitted.map;
}
} // namespace htmr::emr
