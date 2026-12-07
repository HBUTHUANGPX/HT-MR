#include "hand_grab.hpp"
#include "emr/dexterous/hand_pipeline.hpp"
#include "emr/dexterous/cavity_object_parts.hpp"
#include <bit>
#include <iostream>
using namespace htmr::emr;
int main(int argc,char**argv){try{
 if(argc!=5)throw std::runtime_error("usage: grab-root models assets config-root");
 const std::filesystem::path root=argv[1],config=argv[4];
 auto raw=hoi::load_grab_hoi_input(root/"s1/fixture.npz",root,argv[2],root/"mano");
 auto scene=hoi::grab_hand_scenes(raw)[0];
 // Put an open box beside the measured fingertips so its convex cavity plug
 // participates in the prior's collision rows; a distant object cannot expose
 // selection of the wrong preset.
 auto&object=scene.contact.bodies.at(0);
 const auto human=prepare_human_hand(scene.human.motion,scene.human.surface,scene.human.mapping,"right");
 Eigen::Vector3d center=human.frames.at(0).keypoints[0]+Eigen::Vector3d(0,0,-.035);
 object.mesh.vertices.clear();
 object.mesh.faces.clear();
 const std::vector<Eigen::Vector3i> faces={{0,4,6},{0,6,2},{1,3,7},{1,7,5},{0,1,5},{0,5,4},{2,6,7},{2,7,3},{0,2,3},{0,3,1},{4,5,7},{4,7,6}};
 auto box=[&](Eigen::Vector3d lo,Eigen::Vector3d hi){int base=object.mesh.vertices.size();
  for(int x=0;x<2;++x)for(int y=0;y<2;++y)for(int z=0;z<2;++z)object.mesh.vertices.push_back(center+Eigen::Vector3d(x?hi[0]:lo[0],y?hi[1]:lo[1],z?hi[2]:lo[2]));
  for(auto f:faces)object.mesh.faces.push_back((f.array()+base).matrix());};
 box({-.04,-.04,-.04},{.04,.04,-.038});
 box({-.04,-.04,-.038},{-.038,.04,.04});box({.038,-.04,-.038},{.04,.04,.04});
 box({-.038,-.04,-.038},{.038,-.038,.04});box({-.038,.038,-.038},{.038,.04,.04});
 object.poses.assign(raw.source_frames.size(),Eigen::Matrix4d::Identity());
 auto spec=load_hand_robot_spec(config/"robots/sharpa_wave.json",argv[3]);
 auto options=load_hand_pipeline_options(config/"dexterous/mano_to_sharpa_wave.json","fast",true);
 options.init_source="keypoints";options.surface.cavity_plug_mm=-1;
 options.interaction.cavity_plug_mm=0;
 options.polish=false;options.surface_iterations=0;
 options.preparation.sequence.max_iterations=1;options.preparation.sequence.free_iterations=1;
 auto expected_settings=options.interaction;expected_settings.cavity_plug_mm=-1;
 auto expected=run_hand_keypoints(spec,scene.human,scene.contact,expected_settings);
 auto wrong=run_hand_keypoints(spec,scene.human,scene.contact,options.interaction);
 if(!wrong.metric_solids.empty()&&wrong.metric_solids[0]){auto plugs=prepare_hand_cavity_parts(*wrong.metric_solids[0]);if(plugs.parts.empty())throw std::runtime_error("cavity regression setup lacks convex plugs");}
 std::cout<<"cavity controls: solids="<<wrong.metric_solids.size()<<" q_difference="<<(wrong.q-expected.q).cwiseAbs().maxCoeff()<<std::endl;
 if(wrong.metric_solids.empty()||!wrong.metric_solids[0])throw std::runtime_error("cavity regression setup lacks cavity");
 auto actual=run_hand_keypoint_prior(spec,scene.human,scene.contact,options);
 if(!actual.metric_solids.empty())throw std::runtime_error("surface-disabled cavity leaked from standalone keypoint settings into reusable prior");
 if(!actual.keypoint_result)throw std::runtime_error("pipeline omitted keypoint prior");
 auto&a=actual.keypoint_result->q;auto&b=expected.q;
 if(a.rows()!=b.rows()||a.cols()!=b.cols())throw std::runtime_error("prior shape");
 size_t differences=0;
 for(int i=0;i<a.size();++i)differences+=std::bit_cast<uint64_t>(a.data()[i])!=std::bit_cast<uint64_t>(b.data()[i]);
 options.surface.cavity_plug_mm=0;options.interaction.cavity_plug_mm=-1;
 auto enabled=run_hand_keypoint_prior(spec,scene.human,scene.contact,options);
 if(enabled.metric_solids.size()!=wrong.metric_solids.size()||!enabled.metric_solids[0]||
    enabled.metric_solids[0]->filled!=wrong.metric_solids[0]->filled||
    enabled.metric_solids[0]->depth!=wrong.metric_solids[0]->depth)
  throw std::runtime_error("surface-enabled prior lost or changed its collision solid");
 for(int i=0;i<enabled.q.size();++i)differences+=std::bit_cast<uint64_t>(enabled.q.data()[i])!=std::bit_cast<uint64_t>(wrong.q.data()[i]);
 std::cout<<"surface-selected cavity prior values="<<a.size()<<" differences="<<differences<<'\n';
 return differences?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
