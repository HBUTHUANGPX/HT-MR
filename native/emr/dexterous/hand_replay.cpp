#include "hand_replay_io.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
int main(int argc,char** argv){try{
 using namespace htmr::emr;
 if(argc!=5)throw std::runtime_error("usage: hand-replay geometry.txt hand.urdf frames.txt output.txt");
 std::ifstream geom(argv[1]),frames(argv[3]);if(!geom||!frames)throw std::runtime_error("cannot open hand inputs");
 const auto model=DexterousHandModel::load(geom,argv[2]);int count;const auto options=hand_io::header(frames,count);
 std::ofstream out(argv[4]);if(!out)throw std::runtime_error("cannot open output");out<<std::setprecision(17)<<670045<<' '<<count<<'\n';
 auto carry=dexterous_init_hand_carry(model);
 for(int i=0;i<count;++i){auto input=hand_io::frame(frames,model.geometry());auto result=dexterous_solve_hand_frame(model,input,carry,options);carry=result.carry;
  out<<carry.q.transpose()<<'\n';for(const auto& p:carry.selected_local)out<<p.transpose()<<'\n';out<<carry.active.transpose()<<'\n';const auto& r=result.solve.result;
  out<<r.encoded_iterations()<<' '<<r.evaluation.merit<<' '<<r.evaluation.internal_cost<<' '<<r.evaluation.total<<' '<<r.evaluation.violation<<' '<<result.solve.rescued<<'\n';out.flush();
  std::cout<<"frame="<<i<<" iterations="<<r.iterations<<" accepted="<<r.accepted<<" merit="<<r.evaluation.merit<<" violation="<<r.evaluation.violation<<" rescued="<<result.solve.rescued<<std::endl;
 }
 return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
