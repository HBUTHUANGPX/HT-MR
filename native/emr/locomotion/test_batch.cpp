#include "batch.hpp"
#include "soma.hpp"
#include <cstring>
#include <iostream>
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::filesystem::path root=argv[1];htmr::emr::RunnerOptions o;o.repository_root=root;o.human_model="soma";htmr::emr::LocomotionRunner runner(o);
 auto motion=htmr::emr::load_prepared_soma_npz(root/"native/emr/human/fixtures/soma-random.npz");
 std::vector<htmr::emr::HumanMotion> motions{motion.slice(0,3),motion.slice(0,2),motion.slice(0,5)};motions[1].fps=60.;
 auto serial=htmr::emr::retarget_many(runner,motions,1,8);auto parallel=htmr::emr::retarget_many(runner,motions,2,8);
 for(size_t i=0;i<motions.size();++i){auto&a=serial[i];auto&b=parallel[i];if(a.q.rows()!=static_cast<int>(motions[i].num_frames())||a.q.cols()!=36||a.fps!=motions[i].fps||std::memcmp(a.q.data(),b.q.data(),a.q.size()*8))throw std::runtime_error("batch order/serial-worker mismatch");if(a.meta.json()!=b.meta.json())throw std::runtime_error("metadata changed across workers");auto expected=i==1?1.:0.;if(a.timing.find("batch_index")->real!=expected||a.timing.find("batch_compile_s")->real!=0.)throw std::runtime_error("batch timing/index contract");}
 int rejected=0;
 try{htmr::emr::retarget_many(runner,{},1,8);}catch(const std::exception&){++rejected;}
 try{htmr::emr::retarget_many(runner,motions,0,8);}catch(const std::exception&){++rejected;}
 try{htmr::emr::retarget_many(runner,motions,1,-1);}catch(const std::exception&){++rejected;}
 motions[1].human_model="smplx";try{htmr::emr::retarget_many(runner,motions,1,8);}catch(const std::exception&){++rejected;}
 if(rejected!=4)throw std::runtime_error("invalid batches not rejected");
 std::cout<<"mixed fps order, worker parity and invalid batches verified\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
