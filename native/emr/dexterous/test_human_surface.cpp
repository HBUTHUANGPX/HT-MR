#include "human_surface.hpp"
#include "emr/human/numeric.hpp"
#include <bit>
#include <iostream>
#include <iomanip>
#include <map>
using namespace htmr::emr;
int main(int argc,char**argv){try{
  if(argc<3)throw std::runtime_error("model root and external source fixture required");
  bool exact=argc>3&&std::string(argv[3])=="--byte-exact";
  auto data=umr::load_cache(argv[2]);std::map<std::string,umr::Array> a;
  for(auto&[k,v]:data)a.emplace(k,umr::contiguous_array(v));
  auto number=[&](const std::string&k,size_t i){return detail::numeric_value(a.at(k),i);};
  const int T=a.at("poses").shape[0];SmplxParams p;p.poses.resize(T,165);p.translation.resize(T,3);p.betas.resize(10);
  for(int t=0;t<T;++t){for(int j=0;j<165;++j)p.poses(t,j)=number("poses",t*165+j);for(int j=0;j<3;++j)p.translation(t,j)=number("trans",t*3+j);}
  for(int i=0;i<10;++i)p.betas[i]=number("betas",i);p.expression=a.at("expression");
  if(a.contains("template_vertices"))p.template_vertices=a.at("template_vertices");
  if(a.contains("flat_hand_mean"))p.flat_hand_mean=number("flat_hand_mean",0)!=0;
  size_t count=0,mismatch=0;double error=0;
  auto check=[&](double x,double y){if(!std::isfinite(x)||!std::isfinite(y))throw std::runtime_error("nonfinite surface");++count;error=std::max(error,std::abs(x-y));mismatch+=exact?std::bit_cast<uint64_t>(x)!=std::bit_cast<uint64_t>(y):std::abs(x-y)>1e-12;};
  auto body=smplx_hand_body_surface(p,argv[1]);
  if(body.vertices.size()!=size_t(T)||body.vertices[0].size()!=a.at("vertices").shape[1])throw std::runtime_error("surface dimensions");
  size_t i=0;for(auto&f:body.vertices)for(auto&v:f)for(int k=0;k<3;++k)check(v[k],number("vertices",i++));
  i=0;for(auto&v:body.motion.positions)for(int k=0;k<3;++k)check(v[k],number("joints",i++));
  for(std::string side:{"left","right"}){
    auto h=smplx_hand_input(p,argv[1],side);
    if(h.body_vertex_ids.size()!=a.at(side+"_ids").shape[0]||h.surface.faces.size()!=a.at(side+"_faces").shape[0])throw std::runtime_error("hand extraction dimensions");
    for(size_t v=0;v<h.body_vertex_ids.size();++v){check(h.body_vertex_ids[v],number(side+"_ids",v));check(h.surface.regions[v],number(side+"_regions",v));check((*h.surface.palmar)[v],number(side+"_palmar",v));for(int t=0;t<T;++t)for(int k=0;k<3;++k)check(h.surface.vertices[t][v][k],body.vertices[t][h.body_vertex_ids[v]][k]);}
    for(size_t f=0;f<h.surface.faces.size();++f)for(int k=0;k<3;++k)check(h.surface.faces[f][k],number(side+"_faces",3*f+k));
    for(int f=0;f<5;++f){check(h.mapping.keypoint_vertices[4+4*f],number(side+"_tips",f));check((*h.surface.apex_vertices)[f],number(side+"_apex",f));}
    auto hand=prepare_human_hand(h.motion,h.surface,h.mapping,side);
    if(hand.frames.size()!=size_t(T))throw std::runtime_error("prepared frame count");
  }
  std::cout<<std::setprecision(17)<<"full SMPL-X surface+binding values="<<count<<" mismatch="<<mismatch<<" max_abs="<<error<<'\n';return mismatch?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
