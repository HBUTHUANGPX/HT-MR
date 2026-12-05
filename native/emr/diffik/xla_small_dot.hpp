#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
namespace htmr::emr::detail {
// Pinned XLA CPU elemental-dot profile. LLVM O3 uses an unroll threshold
// of 300 and a two-instruction back edge; loop body costs below are for
// this emitter, not fitted QP values. See ubuntu-assembly-small evidence.
template<class Lhs,class Rhs>
double xla_elemental_dot(Eigen::Index r,Eigen::Index n,Lhs lhs,Rhs rhs,bool square=false){
  // DotDecomposer lowers a unit contraction to multiply, without a +0 seed.
  if(r==1)return lhs(0)*rhs(0);
  if((square?6:n==1?9:10)*r+2<300){double value=0.;for(Eigen::Index i=0;i<r;++i)value=std::fma(lhs(i),rhs(i),value);return value;}
  // The fused weighted dot's LLVM loop has four four-lane accumulators,
  // followed by four/two/scalar epilogues. Unrolled vector bodies use
  // the same interleave rule but undergo DAGCombiner FMA-chain splicing.
  // LLVM LoopVectorize selects the power-of-two interleave factor from
  // lower/upper trip-count bounds, preferring the smaller scalar epilogue.
  auto floor_power2=[](Eigen::Index x){int p=1;while(p*2<=x)p*=2;return p;};
  const bool interleaved=!square&&n>1&&n<=8;
  const Eigen::Index available=r-(interleaved?1:0);
  int ic_lo=floor_power2(std::max<Eigen::Index>(1,std::min<Eigen::Index>(4,available/8)));
  int ic_hi=floor_power2(std::max<Eigen::Index>(1,std::min<Eigen::Index>(4,available/4)));
  const int ic=available%(4*ic_lo)==available%(4*ic_hi)?ic_hi:ic_lo,lanes_count=4*ic;
  Eigen::Index i=0;double x[4]={0.,-0.,-0.,-0.};
  const bool outer_unrolled=!square&&16*n+2<300;
  const Eigen::Index end=available/lanes_count*lanes_count;
  // X86 code-size costs after vectorization: four arithmetic/load groups,
  // plus induction. Strided loads use one shuffle per two 512-bit inputs;
  // larger strides are scalarized gathers in this pinned 256-bit profile.
  const Eigen::Index vector_cost=square?21:n==1?33:interleaved?33+4*((3*n+16)/16):72;
  const bool inner_unrolled=vector_cost*(end/lanes_count)+2<300;
  if(inner_unrolled&&!outer_unrolled){
   // LLVM unrolls the vector body here. DAGCombiner::visitFADDForFMACombine
   // splices a group's terminal multiply into the preceding FMA chain.
   // Thus noninitial groups consume their second product before their first.

   for(int group=0;group<ic;++group){
    for(Eigen::Index block=0;block<end/lanes_count;++block){
     const Eigen::Index slot=group&&block<2?1-block:block;
     const Eigen::Index row=slot*lanes_count+group*4;
     for(int k=0;k<4;++k)x[k]=std::fma(lhs(row+k),rhs(row+k),x[k]);
    }
   }
   i=end;
  }else{
   double lanes[16];for(auto&v:lanes)v=-0.;lanes[0]=0.;
   for(;i<end;i+=lanes_count)for(int k=0;k<lanes_count;++k){
    // Fully unrolled outer loops let LLVM fold the negation into FNMSUB.
    // This blocks cross-group FMA splicing; only the first pair is reversed.
    lanes[k]=inner_unrolled&&i==lanes_count&&k>=4
      ?std::fma(lhs(k),rhs(k),lhs(i+k)*rhs(i+k))
      :std::fma(lhs(i+k),rhs(i+k),lanes[k]);
   }
   for(int k=0;k<4;++k){x[k]=lanes[k];for(int group=1;group<ic;++group)x[k]=lanes[group*4+k]+x[k];}
  }
  double value=(x[3]+x[1])+(x[2]+x[0]);
  int epilogue_width=ic<4||r%lanes_count==0?1:r-i>=4?4:r-i>=2?2:1;
  if(!square&&n<=8&&ic==4&&epilogue_width>1){
   // LoopVectorizationPlanner::isMoreProfitable counts complete vector
   // iterations plus scalar remainder; ties retain the smaller VF.
   const int tail=r%lanes_count;
   if(tail/2+tail%2<=tail/4+tail%4)epilogue_width=2;
  }
  for(int width:{epilogue_width,1}){
   if(i+width>r)continue;double tail[4]={value,-0.,-0.,-0.};
   for(;i+width<=r-(interleaved&&width>1?1:0);i+=width)for(int k=0;k<width;++k)tail[k]=std::fma(lhs(i+k),rhs(i+k),tail[k]);
   value=width==4?(tail[3]+tail[1])+(tail[2]+tail[0]):width==2?tail[1]+tail[0]:tail[0];
  }
  return value;
}
}
