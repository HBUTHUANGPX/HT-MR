#include "hand_labels.hpp"
#include "emr/human/numeric.hpp"
#include <iostream>
#include <map>
using namespace htmr::emr;
int main(int argc,char**argv){try{
 auto data=umr::load_cache(argv[1]);std::map<std::string,umr::Array>a;for(auto&[k,v]:data)a.emplace(k,umr::contiguous_array(v));
 auto n=[&](const std::string&k,int i){return detail::numeric_value(a.at(k),i);};
 for(std::string side:{"left","right"}){int V=a.at(side+"_ids").shape[0],F=a.at(side+"_faces").shape[0];HandPoints vertices(V);HandKeypoints kp;std::vector<Eigen::Vector3i>faces(F);std::vector<int>parts(V);
 for(int v=0;v<V;++v){parts[v]=n(side+"_parts",v);for(int j=0;j<3;++j)vertices[v][j]=n(side+"_flat_vertices",v*3+j);}for(int k=0;k<21;++k)for(int j=0;j<3;++j)kp[k][j]=n(side+"_flat_keypoints",k*3+j);for(int f=0;f<F;++f)for(int j=0;j<3;++j)faces[f][j]=n(side+"_faces",f*3+j);
 auto labels=label_mano_hand_surface(vertices,kp,faces,parts,side);
 for(int v=0;v<V;++v)if(labels.regions[v]!=n(side+"_regions",v)||labels.palmar[v]!=bool(n(side+"_palmar",v)))throw std::runtime_error(side+" region/palmar differs at "+std::to_string(v));
 for(int f=0;f<5;++f)if(labels.apex_vertices[f]!=n(side+"_apex",f))throw std::runtime_error(side+" apex differs");
 auto input=make_native_hand_input({kp},{vertices},faces,labels,30.);auto prep=prepare_human_hand(input.motion,input.surface,input.mapping,side);
 for(int f=0;f<5;++f)if(prep.frames[0].apex[f]!=vertices[labels.apex_vertices[f]])throw std::runtime_error("lost fixed apex");
 std::cout<<side<<" original flat labels/mask/apex exact vertices="<<V<<'\n';
 }return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
