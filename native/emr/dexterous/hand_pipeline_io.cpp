#include "hand_pipeline_io.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include <cstring>
#include <cmath>
#include <stdexcept>
namespace htmr::emr {
namespace {
umr::Array doubles(const std::vector<size_t>& shape,const std::vector<double>& data){
 std::vector<std::byte> bytes(data.size()*sizeof(double));
 if(!bytes.empty())std::memcpy(bytes.data(),data.data(),bytes.size());
 return umr::make_array("<f8",shape,false,std::move(bytes));
}
umr::Array matrix(const Eigen::MatrixXd& m){
 std::vector<double> data;data.reserve(m.size());
 for(Eigen::Index i=0;i<m.rows();++i)for(Eigen::Index j=0;j<m.cols();++j)data.push_back(m(i,j));
 return doubles({static_cast<size_t>(m.rows()),static_cast<size_t>(m.cols())},data);
}
}
void save_hand_pipeline_npz(const std::filesystem::path& path,const HandPipelineResult& result,
 double fps,const std::string& method,const umr::Value& metadata,const umr::Value& anchor_metadata,
 const Eigen::MatrixXd* left_robot){
 const size_t T=result.anchors.size();
 if(!T||result.q.rows()!=static_cast<Eigen::Index>(T)||result.q.cols()<6||
   result.q_raw.rows()!=result.q.rows()||result.q_raw.cols()!=result.q.cols()||
   result.q_init.rows()!=result.q.rows()||result.q_init.cols()!=result.q.cols()||
   !result.q.allFinite()||!result.q_raw.allFinite()||!result.q_init.allFinite()||
   !(fps>0)||!std::isfinite(fps)||method.empty()||method.find_first_of("/\\")!=std::string::npos)
  throw std::invalid_argument("hand output: invalid trajectory, method or fps");
 std::vector<double> centres,directions,forces;std::vector<std::byte> active;
 centres.reserve(T*54);directions.reserve(T*54);forces.reserve(T*18);active.reserve(T*18);
 for(const auto& frame:result.anchors)for(const auto& a:frame){
  if(!a.point.allFinite()||!a.direction.allFinite()||!std::isfinite(a.force))
   throw std::invalid_argument("hand output: nonfinite anchor");
  for(int k=0;k<3;++k){centres.push_back(a.point[k]);directions.push_back(a.direction[k]);}
  forces.push_back(a.force);active.push_back(static_cast<std::byte>(a.active));
 }
 std::vector<std::string> regions;
 for(const char* finger:{"thumb","index","middle","ring","pinky"})
  for(const char* segment:{"proximal","middle","distal"})regions.push_back(std::string(finger)+"_"+segment);
 for(const char* palm:{"palm","upper_palm","pinky_base"})regions.emplace_back(palm);
 auto meta=metadata;auto methods=umr::Value::array();methods.items.push_back(umr::Value::string(method));meta.set("methods",std::move(methods));
 umr::Cache arrays{{"q_"+method,matrix(result.q)},{"q_"+method+"_raw",matrix(result.q_raw)},
  {"q_"+method+"_init",matrix(result.q_init)},
  {"anchors_region_names",umr::unicode_strings(regions)},
  {"anchors_c",doubles({T,18,3},centres)},{"anchors_d",doubles({T,18,3},directions)},
  {"anchors_F",doubles({T,18},forces)},
  {"anchors_active",umr::make_array("|b1",{T,18},false,std::move(active))},
  {"anchors_fps",doubles({}, {fps})},{"anchors_meta",umr::unicode_scalar(anchor_metadata.json())},
  {"meta",umr::unicode_scalar(meta.json())}};
 if(left_robot){
  if(left_robot->rows()!=result.q.rows()||left_robot->cols()!=result.q.cols()||!left_robot->allFinite())
   throw std::invalid_argument("hand output: left robot trajectory dimensions");
  arrays.emplace_back("q_"+method+"_left_robot",matrix(*left_robot));
 }
 umr::save_result_npz(path,arrays,true);
}
}
