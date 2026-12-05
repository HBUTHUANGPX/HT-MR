#include "hand_postprocess.hpp"
#include "hand_replay_io.hpp"
#include <bit>
#include <filesystem>
#include <fstream>
#include <iostream>
using namespace htmr::emr;
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("usage: hand-polish original-hand-fixture original-polish-fixture");
 const std::filesystem::path root=argv[1];std::ifstream geometry(root/"geometry.txt"),frames(root/"frames.txt"),expected(argv[2]);
 auto model=DexterousHandModel::load(geometry,(root/"right_sharpa_wave.urdf").string());int T;
 auto options=hand_io::header(frames,T);std::vector<DexterousHandFrameInput> inputs;
 for(int t=0;t<T;++t)inputs.push_back(hand_io::frame(frames,model.geometry()));
 std::string magic;int rows,cols;expected>>magic>>rows>>cols;
 if(magic!="HTPOL001"||rows!=T||cols!=model.robot().nv())throw std::runtime_error("polish reference header");
 Eigen::MatrixXd reference(rows,cols),q(rows,cols),metrics(rows,3);
 hand_io::values(expected,reference);hand_io::values(expected,q);hand_io::values(expected,metrics);
 expected>>std::ws;if(expected.peek()!=EOF)throw std::runtime_error("trailing polish reference");
 const auto result=polish_hand_trajectory(model,inputs,reference,options);
 size_t values=0,mismatch=0;double max_abs=0;
 auto compare=[&](double a,double b){++values;if(std::bit_cast<uint64_t>(a)!=std::bit_cast<uint64_t>(b))++mismatch;max_abs=std::max(max_abs,std::abs(a-b));};
 for(int t=0;t<T;++t){
  if(!result[t].carry.q.allFinite())throw std::runtime_error("nonfinite polished pose");
  for(int j=0;j<cols;++j)compare(result[t].carry.q[j],q(t,j));
  const auto& solve=result[t].solve.result;
  std::cout<<"frame="<<t<<" q_max_abs="<<(result[t].carry.q-q.row(t).transpose()).cwiseAbs().maxCoeff()
   <<" iters="<<solve.encoded_iterations()<<" expected_iters="<<metrics(t,0)
   <<" total_delta="<<solve.evaluation.total-metrics(t,1)<<" violation_delta="<<solve.evaluation.violation-metrics(t,2)<<'\n';
  compare(solve.encoded_iterations(),metrics(t,0));compare(solve.evaluation.total,metrics(t,1));compare(solve.evaluation.violation,metrics(t,2));
 }
 std::cout<<"original polish values="<<values<<" mismatches="<<mismatch<<" max_abs="<<max_abs<<'\n';
 return mismatch?1:0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}
