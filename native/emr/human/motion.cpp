#include "motion.hpp"
#include "soma.hpp"
#include "smplx.hpp"
#include <cstdlib>
#include <stdexcept>
namespace htmr::emr {
HumanMotion load_motion_npz(const std::filesystem::path&path,const std::filesystem::path&models,const std::filesystem::path&data_root,const std::filesystem::path&repository_root){
 bool soma=false;{auto c=umr::load_cache(path);for(const auto&[key,a]:c)if(key=="identity_model_type")soma=true;}
 if(soma)return load_prepared_soma_npz(path,data_root,repository_root);
#ifdef HTMR_EMR_SMPLX_AVAILABLE
 auto root=models;if(root.empty())if(const char*env=std::getenv("EMR_BODY_MODELS_DIR"))root=env;
 if(root.empty())throw std::invalid_argument("SMPL-X input requires a body-model directory or EMR_BODY_MODELS_DIR");
 return smplx_motion(read_smplx_npz(path,{},data_root,repository_root),root);
#else
 throw std::invalid_argument("SMPL-X input requires the native ATen body-model build");
#endif
}
}
