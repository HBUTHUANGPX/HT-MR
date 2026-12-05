#include "hand_window.hpp"
#include "hand_replay_io.hpp"
#include <bit>
#include <filesystem>
#include <fstream>
#include <iostream>
using namespace htmr::emr;
namespace {
void same(const Eigen::VectorXd& a,const Eigen::VectorXd& b){
 if(a.size()!=b.size())throw std::runtime_error("window pose dimensions");
 for(Eigen::Index i=0;i<a.size();++i)if(std::bit_cast<uint64_t>(a[i])!=std::bit_cast<uint64_t>(b[i]))
  throw std::runtime_error("window preserved/recomputed pose bits differ");
}
}
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("hand fixture directory required");
 const std::filesystem::path root=argv[1];std::ifstream geometry(root/"geometry.txt"),frames(root/"frames.txt");
 auto model=DexterousHandModel::load(geometry,(root/"right_sharpa_wave.urdf").string());int T;
 const auto options=hand_io::header(frames,T);std::vector<DexterousHandFrameInput> inputs;
 for(int t=0;t<T;++t)inputs.push_back(hand_io::frame(frames,model.geometry()));
 auto carry=dexterous_init_hand_carry(model);std::vector<DexterousHandFrameResult> base;
 for(const auto& input:inputs){auto r=dexterous_solve_hand_frame(model,input,carry,options);carry=r.carry;base.push_back(std::move(r));}
 auto unchanged=replay_hand_window(model,inputs,base,std::vector<bool>(T,false),options);
 if(unchanged.frames_solved||unchanged.segments)throw std::runtime_error("empty window solved frames");
 for(int t=0;t<T;++t)same(unchanged.frames[t].carry.q,base[t].carry.q);
 auto entire=replay_hand_window(model,inputs,base,std::vector<bool>(T,true),options);
 if(entire.frames_solved!=size_t(T)||entire.segments!=1)throw std::runtime_error("full window counts");
 for(int t=0;t<T;++t)same(entire.frames[t].carry.q,base[t].carry.q);
 inputs[0].initial_q[0]+=.001;inputs[0].frame.targets.pads[0].anchor[1]+=.003;
 auto all_changed=replay_hand_window(model,inputs,base,std::vector<bool>(T,true),options);
 HandWindowOptions splice;splice.step=4;splice.settle=1;splice.blend=8;
 splice.translation_tolerance=splice.rotation_tolerance=splice.joint_tolerance=1e6;
 std::vector<bool> mask(T,false);mask[0]=true;
 auto partial=replay_hand_window(model,inputs,base,mask,options,splice);
 if(partial.frames_solved!=4||partial.segments!=1||partial.unsettled)throw std::runtime_error("splice statistics");
 same(partial.frames[0].carry.q,all_changed.frames[0].carry.q);
 const Eigen::VectorXd blended=.5*all_changed.frames[1].carry.q+.5*base[1].carry.q;
 same(partial.frames[1].carry.q,blended);
 for(int t=2;t<T;++t)same(partial.frames[t].carry.q,base[t].carry.q);
 mask.assign(T,false);mask[T-1]=true;
 auto tail=replay_hand_window(model,inputs,base,mask,options);
 if(tail.frames_solved!=1)throw std::runtime_error("tail replay recomputed prefix");
 for(int t=0;t<T-1;++t)same(tail.frames[t].carry.q,base[t].carry.q);
 bool rejected=false;try{replay_hand_window(model,inputs,base,{true},options);}catch(const std::invalid_argument&){rejected=true;}
 if(!rejected)throw std::runtime_error("invalid mask accepted");
 std::cout<<"native window empty/full/tail/splice/carry/count checks passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
