#include "mano.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("right and left MANO model paths required");
 for(int side=0;side<2;++side){
  ManoOptions options;options.right=side==0;
  NativeManoModel model(argv[side+1],options);
  const auto rest=model.flat_rest();
  if(rest.vertices.size()!=778||rest.faces.empty()||rest.skinning_part.size()!=778)
   throw std::runtime_error("real MANO topology mismatch");
  ManoParameters parameters;parameters.global_orient=ManoMatrix::Zero(2,3);
  parameters.hand_pose=ManoMatrix::Zero(2,45);parameters.translation=ManoMatrix::Zero(2,3);
  parameters.global_orient.row(1)<<.15,-.07,.21;parameters.hand_pose.row(1).setConstant(.03);
  parameters.translation.row(1)<<.2,-.1,.3;
  const auto sequence=model.forward(parameters);
  if(sequence.vertices.size()!=2||sequence.keypoints.size()!=2||sequence.right!=(side==0))
   throw std::runtime_error("real MANO sequence metadata mismatch");
  for(const auto& frame:sequence.vertices){
   if(frame.size()!=778)throw std::runtime_error("real MANO vertex count mismatch");
   for(const auto& p:frame)if(!p.allFinite())throw std::runtime_error("nonfinite real MANO vertices");
  }
  for(const auto& frame:sequence.keypoints)for(const auto& p:frame)
   if(!p.allFinite())throw std::runtime_error("nonfinite real MANO joints");
  std::cout<<(options.right?"right":"left")<<" model loaded: vertices="<<rest.vertices.size()
   <<" faces="<<rest.faces.size()<<" betas="<<model.num_betas()<<" native forward finite\n";
 }
 return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
