#include "surface_preparation.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage: cavity-only preparation-original.bin");
 std::ifstream in(argv[1],std::ios::binary);auto read=[&]<class T>(){T v;in.read(reinterpret_cast<char*>(&v),sizeof v);if(!in)throw std::runtime_error("truncated preparation fixture");return v;};
 char magic[8];in.read(magic,8);if(std::string(magic,8)!="HTPR0001")throw std::runtime_error("preparation magic");
 read.operator()<uint32_t>();HandObjectBody body;body.mesh.vertices.resize(read.operator()<uint32_t>());
 for(auto&p:body.mesh.vertices)for(int j=0;j<3;++j)p[j]=read.operator()<double>();
 body.mesh.faces.resize(read.operator()<uint32_t>());for(auto&f:body.mesh.faces)for(int j=0;j<3;++j)f[j]=read.operator()<int32_t>();
 // Remove the box roof to exercise a real cavity, retaining original vertices.
 std::erase_if(body.mesh.faces,[&](const auto&f){return body.mesh.vertices[f[0]][2]>0&&body.mesh.vertices[f[1]][2]>0&&body.mesh.vertices[f[2]][2]>0;});
 PreparedHumanHand human;human.frames.resize(1);human.surface.vertices.resize(1);
 human.surface.vertices[0].push_back(Eigen::Vector3d(1,1,1));HandAnchors anchors(1);
 for(auto&a:anchors[0]){a.point.setZero();a.direction.setZero();a.active=false;a.force=0;}
 HandSurfaceSettings settings;settings.surface_iters=0;settings.anchor_max_depth_mm=-1;settings.cavity_plug_mm=0;settings.cavity_pitch=.002;
 HandSurfaceGridOptions options;options.spacing=.003;options.margin=.02;options.surface_samples=12000;options.ray_retry_seed=0;
 auto actual=prepare_hand_surface(human,anchors,{body},settings,options);
 if(actual.solids.size()!=1||!actual.solids[0]||actual.scene.grids.size()!=1||actual.solids[0]->cavity_voxels==0)throw std::runtime_error("cavity-only preparation omitted real cavity");
 settings.surface_iters=1;auto enabled=prepare_hand_surface(human,anchors,{body},settings,options);
 if(actual.solids[0]->depth!=enabled.solids[0]->depth||actual.solids[0]->filled!=enabled.solids[0]->filled||actual.scene.grids[0].values!=enabled.scene.grids[0].values||actual.band_report.applied)throw std::runtime_error("cavity-only preparation differs from enabled preparation");
 settings.surface_iters=0;settings.cavity_plug_mm=-1;auto disabled=prepare_hand_surface(human,anchors,{body},settings,options);
 if(!disabled.scene.grids.empty()||!disabled.solids.empty())throw std::runtime_error("disabled preparation built scene");
 std::cout<<"cavity-only voxels="<<actual.solids[0]->cavity_voxels<<" grid="<<actual.scene.grids[0].values.size()<<" exact; disabled preparation empty\n";
 return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
