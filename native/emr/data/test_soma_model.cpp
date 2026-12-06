#include "soma_model.hpp"
#include "umr/smplx.hpp"
#include <iostream>
#include <map>
int main(int argc,char **argv) {
 try {
  if(argc!=4)throw std::runtime_error("expected ASSETS ORACLE OUTPUT");
  auto data=umr::load_cache(argv[2]);std::map<std::string,umr::Array> a(data.begin(),data.end());
  bool low=umr::array_tensor(a.at("low_lod")).item<bool>();
  htmr::emr::data::ConversionSomaModel model(argv[1],low);
  model.prepare(umr::array_tensor(a.at("identity")),umr::array_tensor(a.at("scales")));
  auto out=model.pose(umr::array_tensor(a.at("local")),umr::array_tensor(a.at("transl")));
  auto rest=model.pose(at::eye(3).view({1,1,3,3}).repeat({1,77,1,1}),at::zeros({1,3}));
  umr::Cache result{{"joints",umr::tensor_array(out.joints)}, {"vertices",umr::tensor_array(out.vertices)},
    {"rest_joints",umr::tensor_array(rest.joints)},{"rest_vertices",umr::tensor_array(rest.vertices)},
    {"joint_orient",umr::tensor_array(model.joint_orient())}};
  umr::save_result_npz(argv[3],result,false);
  for(auto &[k,v]:result){auto x=umr::array_tensor(v),y=umr::array_tensor(a.at(k));
   if(x.sizes()!=y.sizes() || x.scalar_type()!=y.scalar_type())throw std::runtime_error(k+" shape/dtype differs");
   if(!at::isfinite(x).all().item<bool>() || !at::isfinite(y).all().item<bool>())throw std::runtime_error(k+" nonfinite");
   auto e=(x.to(at::kDouble)-y.to(at::kDouble)).abs();
   std::cout<<k<<" max="<<e.max().item<double>()<<" mean="<<e.mean().item<double>()<<'\n';
   if(e.max().item<double>()>1e-5 || e.mean().item<double>()>1e-6)throw std::runtime_error(k+" physical tolerance");
  }
  return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
