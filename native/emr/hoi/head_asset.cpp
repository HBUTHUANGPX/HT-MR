#include "head_asset.hpp"
#include "emr/human/numeric.hpp"
#include "umr/array.hpp"
#include <cstdint>
#include <limits>
#include <stdexcept>

#if HTMR_HOI_ILP64
using BlasInt=std::int64_t;
#else
using BlasInt=int;
#endif
extern "C" void HTMR_HOI_GEMM(int,int,int,BlasInt,BlasInt,BlasInt,double,
    const double*,BlasInt,const double*,BlasInt,double,double*,BlasInt);

namespace htmr::emr::hoi {
namespace {
using RowMatrix=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
RowMatrix matrix_field(const umr::Cache& cache,const std::string& name,bool* fortran=nullptr) {
  for(const auto& [key,raw]:cache)if(key==name){
    const auto a=umr::contiguous_array(raw);
    if(a.shape.size()!=2 || !a.shape[0] || !a.shape[1] ||
       a.shape[0]>static_cast<std::size_t>(std::numeric_limits<BlasInt>::max()) ||
       a.shape[1]>static_cast<std::size_t>(std::numeric_limits<BlasInt>::max()))
      throw std::invalid_argument("HOI neutral model matrix shape: "+name);
    RowMatrix out(a.shape[0],a.shape[1]);
    // contiguous_array preserves the NPY C/F layout; it does not force C order.
    if(fortran)*fortran=a.fortran;
    for(std::size_t r=0;r<a.shape[0];++r)for(std::size_t c=0;c<a.shape[1];++c){
      const auto index=a.fortran?c*a.shape[0]+r:r*a.shape[1]+c;
      out(r,c)=htmr::emr::detail::numeric_value(a,index);
    }
    if(!out.allFinite())throw std::invalid_argument("HOI nonfinite neutral model field: "+name);
    return out;
  }
  throw std::invalid_argument("HOI neutral model missing field: "+name);
}
}
NeutralHeadAsset load_neutral_head(const std::filesystem::path& npz) {
  // Selective native reads avoid pose/shape tensors and any pickle-only metadata.
  const auto cache=umr::load_cache_fields(npz,{"v_template","J_regressor","weights"});
  bool vertices_f=false,regressor_f=false;
  const auto vertices=matrix_field(cache,"v_template",&vertices_f);
  const auto regressor=matrix_field(cache,"J_regressor",&regressor_f);
  const auto weights=matrix_field(cache,"weights");
  if(vertices.cols()!=3 || regressor.cols()!=vertices.rows() || regressor.rows()<=24 ||
     weights.rows()!=vertices.rows() || weights.cols()!=regressor.rows())
    throw std::invalid_argument("HOI neutral model incompatible vertex/joint/weight dimensions");
  RowMatrix joints(regressor.rows(),3);
  // Source model tensors preserve their C/F strides when converted to float64.
  // NumPy handles a Fortran operand as a transposed C buffer in row-major GEMM.
  const Matrix vertices_column_major=vertices,regressor_column_major=regressor;
  constexpr int row_major=101,no_transpose=111,transpose=112;
  HTMR_HOI_GEMM(row_major,regressor_f?transpose:no_transpose,vertices_f?transpose:no_transpose,
    static_cast<BlasInt>(regressor.rows()),3,static_cast<BlasInt>(vertices.rows()),1.,
    regressor_f?regressor_column_major.data():regressor.data(),
    static_cast<BlasInt>(regressor_f?regressor.rows():regressor.cols()),
    vertices_f?vertices_column_major.data():vertices.data(),
    static_cast<BlasInt>(vertices_f?vertices.rows():vertices.cols()),0.,joints.data(),3);
  NeutralHeadAsset out;
  out.vertex_count=vertices.rows();
  out.joints=joints;
  out.head=standard_head(vertices,out.joints,weights);
  return out;
}
}
