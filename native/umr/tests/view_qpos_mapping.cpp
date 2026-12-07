#include "umr/view_workflow.hpp"
#include "umr/view_clip.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include "umr/pickle.hpp"
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <unistd.h>
#include <mujoco/mujoco.h>
using namespace umr;
int main(int argc, char **argv) try {
 char pattern[]="/tmp/umr-view-qpos-XXXXXX";
 auto directory=mkdtemp(pattern);
 if(!directory)throw std::runtime_error("mkdtemp failed");
 auto root=std::filesystem::path(directory);
 struct Cleanup {std::filesystem::path p;~Cleanup(){std::error_code ec;std::filesystem::remove_all(p,ec);}} cleanup{root};
 auto xml=root/"robot.xml";
 std::ofstream(xml)<<R"(<mujoco><worldbody><body name="robot"><freejoint name="root"/><geom size=".1"/><body><joint name="ball" type="ball"/><geom size=".1"/><body><joint name="hip" type="hinge"/><geom size=".1"/><body><joint name="knee" type="slide"/><geom size=".1"/></body></body></body></body></worldbody></mujoco>)";
 auto q=at::arange(26,at::kDouble).reshape({2,13});q.index_put_({at::indexing::Slice(),3},1.);q.index_put_({at::indexing::Slice(),7},1.);
 int tests=0;
 auto run=[&](const Array* names,at::Tensor input){
  Cache fields{{"qpos",tensor_array(input)},{"robot_xml",unicode_scalar(xml.string())}};
  if(names)fields.emplace_back("robot_joint_names",*names);
  auto file=root/"result.npz";save_result_npz(file,fields,false);
  auto options=parse_view_arguments({"--result",file.string(),"--dry-run"},root);
  return array_tensor(prepare_view_clip(options,root).qpos).clone();
 };
 auto equal=[&](const at::Tensor&a,const at::Tensor&b,const char* label){++tests;if(!at::equal(a,b))throw std::runtime_error(label);};
 auto reject=[&](const Array* names,at::Tensor input){++tests;try{run(names,input);}catch(const Error&e){if(e.category=="ValueError")return;throw;}throw std::runtime_error("invalid mapping accepted");};
 auto names=object_string_array({"knee","hip"});
 auto expect=q.clone();expect.select(1,11).copy_(q.select(1,12));expect.select(1,12).copy_(q.select(1,11));
 equal(run(&names,q),expect,"reordered named qpos was not mapped");
 names=unicode_strings({"hip","knee"});equal(run(&names,q),q,"default named order changed");
 equal(run(nullptr,q),q,"legacy unnamed order changed");
 for(auto list:std::vector<std::vector<std::string>>{{"hip"},{"hip","hip"},{"hip","unknown"},{"hip","root"},{"hip","ball"}}){
  names=object_string_array(list);reject(&names,q);
 }
 names=unicode_strings({"hip","knee"});names.shape={1,2};reject(&names,q);
 names=unicode_strings({"hip","knee"});reject(&names,q.slice(1,0,12));reject(&names,at::zeros({2,14},at::kDouble));
 reject(nullptr,q.slice(1,0,12));reject(nullptr,at::zeros({2,14},at::kDouble));
 auto numeric=tensor_array(at::zeros({2},at::kDouble));reject(&numeric,q);

 // The original robot includes non-scalar blocks; appended objects must not
 // participate in robot_joint_names validation or shift its scalar addresses.
 auto object_dir=root/"objects";std::filesystem::create_directory(object_dir);
 std::ofstream(object_dir/"box.xml")<<R"(<mujoco><worldbody><body name="box"><geom size=".1"/></body></worldbody></mujoco>)";
 std::ofstream(object_dir/"prop_box.csv")<<"px,py,pz,qx,qy,qz,qw\n1,2,3,0,0,0,1\n4,5,6,0,0,1,0\n";
 auto object_run=[&](const Array* joint_names,at::Tensor input,bool both,bool source_ids){
  Cache fields{{"qpos",tensor_array(input)},{"robot_xml",unicode_scalar(xml.string())},
    {"source_object_dir",unicode_scalar(object_dir.string())},
    {"viewer_object_motion_in_retarget_frame",tensor_array(at::scalar_tensor(source_ids?0:1,at::kInt))},
    {"noitom_convert_y_up",tensor_array(at::scalar_tensor(0,at::kInt))},
    {"noitom_ground_align",tensor_array(at::scalar_tensor(0,at::kInt))},
    {"frame_ids",tensor_array(at::tensor({1,0},at::kInt))}};
  if(joint_names)fields.emplace_back("robot_joint_names",*joint_names);
  auto file=root/"object-result.npz";save_result_npz(file,fields,false);
  std::vector<std::string> args{"--result",file.string(),"--dry-run","--start","1","--end","2","--source-object-offset","8","16","32"};
  if(!both)args.emplace_back("--no-show-robot-objects");
  return prepare_view_clip(parse_view_arguments(args,root),root);
 };
 names=object_string_array({"knee","hip"});
 for(bool both:{false,true})for(bool source_ids:{false,true})for(bool named:{false,true}){
  auto clip=object_run(named?&names:nullptr,q,both,source_ids);
  char error[2048]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_loadXML(clip.xml.c_str(),nullptr,error,sizeof(error)),mj_deleteModel);
  if(!model)throw std::runtime_error(error);
  auto result=array_tensor(clip.qpos);
  ++tests;if(model->nq!=(both?27:20)||result.size(0)!=1||result.size(1)!=model->nq)throw std::runtime_error("object extension dimensions");
  equal(result.slice(1,0,13),(named?expect:q).slice(0,1,2),"object extension changed robot mapping");
  for(const auto& role:std::vector<std::string>{"source","robot"}){
   if(role=="robot"&&!both)continue;
   auto joint_name="source_object_0_"+role+"_box_box_freejoint";
   auto j=mj_name2id(model.get(),mjOBJ_JOINT,joint_name.c_str());
   ++tests;if(j<0||model->jnt_type[j]!=mjJNT_FREE)throw std::runtime_error("appended freejoint missing");
   auto adr=model->jnt_qposadr[j];
   auto pose=source_ids?at::tensor({1.,2.,3.,1.,0.,0.,0.},at::kDouble):at::tensor({4.,5.,6.,0.,0.,0.,1.},at::kDouble);
   if(role=="source")pose.slice(0,0,3).add_(at::tensor({8.,16.,32.},at::kDouble));
   equal(result.slice(1,adr,adr+7),pose.unsqueeze(0),"object pose/frame/offset mismatch");
  }
 }
 for(int width:{12,14,20}){
  ++tests;bool rejected=false;
  try{object_run(&names,at::zeros({2,width},at::kDouble),false,false);}catch(const Error&e){if(e.category!="ValueError")throw;rejected=true;}
  if(!rejected)throw std::runtime_error("objects masked invalid original robot width");
 }

 if(argc>1){
  auto repo=std::filesystem::path(argv[1]);
  xml=repo/"assets/robots/unitree_g1/g1_29dof.xml";
  char error[2048]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_loadXML(xml.c_str(),nullptr,error,sizeof(error)),mj_deleteModel);
  if(!model)throw std::runtime_error(error);
  q=at::from_blob(model->qpos0,{model->nq},at::kDouble).unsqueeze(0).repeat({2,1});
  std::vector<std::string> joints;std::vector<int> slots;
  for(int j=0;j<model->njnt;++j)if(model->jnt_type[j]==mjJNT_HINGE||model->jnt_type[j]==mjJNT_SLIDE){
   joints.emplace_back(mj_id2name(model.get(),mjOBJ_JOINT,j));slots.push_back(model->jnt_qposadr[j]);
   q.select(1,slots.back()).fill_(.001*j);
  }
  names=object_string_array(joints);equal(run(&names,q),q,"G1 default order changed");
  std::reverse(joints.begin(),joints.end());names=object_string_array(joints);
  auto reversed=q.clone();for(size_t i=0;i<slots.size();++i)reversed.select(1,slots[i]).copy_(q.select(1,slots[slots.size()-1-i]));
  equal(run(&names,reversed),q,"G1 reversed order changed");
  if(argc>2){
   names=object_string_array(std::vector<std::string>(joints.rbegin(),joints.rend()));
   run(&names,q);
   auto options=parse_view_arguments({"--result",(root/"result.npz").string(),"--record-video",argv[2],"--record-width","64","--record-height","64"},repo);
   run_view_workflow(options,repo);
   if(!std::filesystem::exists(argv[2])||std::filesystem::file_size(argv[2])==0)throw std::runtime_error("G1 video missing");
   ++tests;
  }
 }
 std::cout<<tests<<" qpos mapping checks passed\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
