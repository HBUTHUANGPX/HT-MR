#include "hand_window.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace htmr::emr {
HandWindowResult replay_hand_window(const DexterousHandModel& model,
 const std::vector<DexterousHandFrameInput>& inputs,const std::vector<DexterousHandFrameResult>& base,
 const std::vector<bool>& window,const DexterousHandSequenceOptions& sequence,const HandWindowOptions& options){
 const size_t T=inputs.size();const int nv=model.robot().nv();
 if(base.size()!=T||window.size()!=T||options.step<1||options.step>64||options.settle<0||
   options.max_tail<0||options.blend<0||options.translation_tolerance<0||options.rotation_tolerance<0||options.joint_tolerance<0)
  throw std::invalid_argument("hand window: dimensions or settings");
 for(const auto& record:base)if(record.carry.q.size()!=nv||!record.carry.q.allFinite())
  throw std::invalid_argument("hand window: invalid base poses");
 HandWindowResult result;result.frames=base;std::vector<size_t> selected;
 for(size_t t=0;t<T;++t)if(window[t])selected.push_back(t);
 size_t index=0;
 while(index<selected.size()){
  const size_t first=selected[index];++result.segments;
  auto carry=first?result.frames[first-1].carry:dexterous_init_hand_carry(model);
  if(first){
   carry.has_previous=true;
   const auto& pads=inputs[first-1].frame.targets.pads;
   if(pads.size()!=static_cast<size_t>(carry.active.size()))throw std::invalid_argument("hand window: preceding activity dimensions");
   for(size_t p=0;p<pads.size();++p)carry.active[p]=pads[p].active;
  }
  size_t last=first,begin=first,end=T;int settled=0;bool stopped=false;
  while(begin<T&&!stopped){
   const size_t chunk_end=std::min(T,begin+options.step);
   for(size_t t=begin;t<chunk_end;++t){
    auto solved=dexterous_solve_hand_frame(model,inputs[t],carry,sequence);
    carry=solved.carry;result.frames[t]=std::move(solved);++result.frames_solved;
   }
   for(size_t t=begin;t<chunk_end;++t){
    if(window[t]){last=t;settled=0;continue;}
    const Eigen::VectorXd difference=(result.frames[t].carry.q-base[t].carry.q).cwiseAbs();
    const bool close=difference.head<3>().maxCoeff()<=options.translation_tolerance&&
     difference.segment<3>(3).maxCoeff()<=options.rotation_tolerance&&
     (nv==6||difference.tail(nv-6).maxCoeff()<=options.joint_tolerance);
    settled=close?settled+1:0;
    if(settled>=options.settle){end=t+1;stopped=true;}
    else if(t-last>=static_cast<size_t>(options.max_tail)){end=t+1;stopped=true;++result.unsettled;}
    if(stopped){
     for(size_t tail=end;tail<chunk_end;++tail)result.frames[tail]=base[tail];
     const size_t lo=std::max(end>static_cast<size_t>(options.blend)?end-options.blend:0,last+1);
     for(size_t fade=lo;fade<end;++fade){
      auto& q=result.frames[fade].carry.q;const auto rotation=q.segment<3>(3).eval();
      const bool far=(rotation-base[fade].carry.q.segment<3>(3)).cwiseAbs().maxCoeff()>.5;
      const double weight=double(fade-lo+1)/double(end-lo+1);
      q=((1.-weight)*q+weight*base[fade].carry.q).eval();
      if(far)q.segment<3>(3)=rotation;
     }
     break;
    }
   }
   begin=chunk_end;
  }
  index=std::lower_bound(selected.begin(),selected.end(),end)-selected.begin();
 }
 return result;
}
}
