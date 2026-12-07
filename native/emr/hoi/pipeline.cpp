#include "pipeline.hpp"
#include "pipeline_config.hpp"
#include "pad_geometry.hpp"
#include "object_pieces.hpp"
#include "object_parts_io.hpp"
#include "pipeline_diagnostics.hpp"
#include "native_hand_scenes.hpp"
#include "floating_overlap.hpp"
#include "floating_obstacles.hpp"
#include "emr/dexterous/cavity_object_parts.hpp"
#include "emr/dexterous/hand_mirror.hpp"
#include "emr/locomotion/motion_setup.hpp"
#include <chrono>
#include <Eigen/LU>
#include <numbers>
#include <algorithm>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
using Clock=std::chrono::steady_clock;
double seconds(Clock::time_point t){return std::chrono::duration<double>(Clock::now()-t).count();}
const umr::Value& value(const umr::Value&v,const char*k){auto*p=v.find(k);if(!p)throw std::invalid_argument(std::string("HOI missing option ")+k);return *p;}
double number(const umr::Value&v,const char*k){const auto&p=value(v,k);return p.kind==umr::Value::Kind::Float?p.real:std::stod(p.text);}
double median(std::vector<double> v){if(v.empty())throw std::invalid_argument("HOI empty median");std::sort(v.begin(),v.end());size_t n=v.size();return n%2?v[n/2]:(v[n/2-1]+v[n/2])/2.;}
double rotation_degrees(const Pose&a,const Pose&b){double tr=0;for(int j=0;j<3;++j)tr+=(a(0,j)*b(0,j)+a(1,j)*b(1,j))+a(2,j)*b(2,j);return std::acos(std::clamp((tr-1.)/2.,-1.,1.))*180./std::numbers::pi;}
std::vector<std::vector<Pose>> part_poses(const ObjectClip&clip,std::span<const Vec3>delta={}){std::vector<std::vector<Pose>> out;for(auto&p:clip.parts)out.push_back(delta.empty()?p.poses:moved(p.poses,delta));return out;}
void palms_at(HumanObjectTargets&targets,std::vector<BodyStageFrame>&frames,std::span<const Vec3>delta,std::span<const Pose>turn={}){
 for(int side=0;side<2;++side){auto&p=targets.object.hands[side];if(!turn.empty())p.smoothed=head_transform_poses(turn,p.smoothed);p.near=moved(p.smoothed,delta);std::vector<Mat3>near,free;for(size_t t=0;t<frames.size();++t){p.target[t].topRightCorner<3,1>()=p.blend[t]*p.near[t].topRightCorner<3,1>()+(1-p.blend[t])*p.free[t].topRightCorner<3,1>();near.push_back(p.near[t].topLeftCorner<3,3>());free.push_back(p.free[t].topLeftCorner<3,3>());}
  if(!turn.empty()){auto r=blend_rotations(near,free,Vector::Ones(frames.size())-p.blend);for(size_t t=0;t<frames.size();++t)p.target[t].topLeftCorner<3,3>()=r[t];}
  for(size_t t=0;t<frames.size();++t)frames[t].palms[side]=p.target[t];
 }targets.object.delta.assign(delta.begin(),delta.end());
}
}
static HoiPipelineResult retarget_impl(const GrabHoiInput&input,std::array<HandPairInput,2> scenes,const CombinedHoiRobot&combined,BodyStage&body,
 const HandRobotSpec&hand,const HandThumbMap&thumb,const HandPipelineOptions&hand_options,
 const StandardHead&head,const HeadAvoidance&avoidance,const umr::Value&cfg,const NativeHeadEvaluator&evaluator,double pad_cavity_depth_mm,const std::vector<std::string>&part_names){
 const size_t T=input.body.num_frames();if(!T||input.source_frames.size()!=T||input.object.object_poses.size()!=T)throw std::invalid_argument("HOI input frame counts");
 body.begin_clip();
 const auto&parts=hoi_parts_setting(cfg,value(input.meta,"dataset").text,input.object.parts.size()>1);
 if(parts.kind!=umr::Value::Kind::Null)load_hoi_convex_parts(scenes,parts.text,value(input.meta,"object").text,part_names);
 auto hand_scenes=scenes;
 if(parts.kind==umr::Value::Kind::Null&&hand_options.variant=="fast")for(auto&s:hand_scenes){
  const auto human=prepare_human_hand(s.human.motion,s.human.surface,s.human.mapping,hand.side);
  s.contact.weights=hand_proximity_contact(human.surface.vertices,s.contact.bodies,s.contact.threshold,s.contact.ray_retry_seed).weights;s.contact.bodies.clear();
 }
 // With no parts folder the reference body/head stages use each raw mesh's hull.
 if(parts.kind==umr::Value::Kind::Null&&hand_options.variant=="fast")
  for(auto&s:scenes)for(auto&b:s.contact.bodies)b.convex_parts={b.mesh.vertices};
 HoiPipelineResult out;
 out.meta.set("object_parts",parts.kind==umr::Value::Kind::Null?umr::Value{}:umr::Value::string(std::filesystem::path(parts.text).filename().string()));
 out.meta.set("dexterous_mode",umr::Value::string(parts.kind==umr::Value::Kind::Null?"hand_mesh_only":"hand_mesh_object_mesh"));
 for(int side=0;side<2;++side){const auto t=Clock::now();auto&s=hand_scenes[side];
  if(hand_options.variant=="keypoints"||hand_options.variant=="interaction_mesh")out.hands[side]=run_hand_keypoints(hand,s.human,s.contact,hand_options.interaction,hand_options.contact);
  else out.hands[side]=run_hand_pipeline(hand,s.human,s.contact,thumb,hand_options);
  out.timing.set(side?"left_hand_solve_s":"right_hand_solve_s",umr::Value::floating(seconds(t)));
  out.timing.set(side?"left_hand_compile_s":"right_hand_compile_s",umr::Value::floating(0));
  out.diagnostics.set(side?"left_hand_feasible_frames":"right_hand_feasible_frames",umr::Value{});
 }
 const auto floating_geometry=derive_hand_production_geometry(hand);
 const std::array<Matrix,2> independent={out.hands[0].q,out.hands[1].q};
 const auto overlap=floating_hand_overlap(evaluator,combined,body.bindings(),floating_geometry.solver.joint_names,independent);
 for(const char*side:{"right","left"})out.diagnostics.set(std::string(side)+"_hand_hand_max_mm",umr::Value::floating(1000.*overlap.maxCoeff()));
 if(hand_options.variant!="keypoints" && hand_options.variant!="interaction_mesh" && 1000.*overlap.maxCoeff()>5.){
  if(hand_options.init_source!="keypoints")throw std::invalid_argument("HOI coupled pass requires keypoint warm prior");
  DexterousHandModel model(floating_geometry.solver,hand.urdf.string(),hand_options.cluster_size);
  for(int side=0;side<2;++side){
   const auto pass_start=Clock::now();const auto&scene=scenes[side];
   HandObjectPartsOptions object_options;object_options.max_planes=int(number(cfg,"object_max_planes"));object_options.near_hand_m.reset();
   HandObjectPartsTrace raw;prepare_hand_object_parts(scene.contact.bodies,T,{},object_options,&raw);
   std::vector<HandObjectConvexBody> convex;
   for(size_t b=0;b<scene.contact.bodies.size();++b)convex.push_back({raw.decomposed_vertices.at(b),scene.contact.bodies[b].poses});
   if(convex.size()==1&&!hand_options.articulated_object&&hand_options.surface.cavity_plug_mm>=0&&!out.hands[side].metric_solids.empty()&&out.hands[side].metric_solids[0]){
    HandCavityPartsOptions cavity;cavity.min_depth_m=.001*hand_options.surface.cavity_plug_mm;cavity.max_planes=object_options.max_planes;
    auto plugs=prepare_hand_cavity_parts(*out.hands[side].metric_solids[0],cavity);
    convex[0].parts.insert(convex[0].parts.end(),plugs.parts.begin(),plugs.parts.end());
   }
   const auto count=convex.size();auto other=floating_hand_obstacles(model,out.hands[1-side].q,combined.hand_mirror);
   convex.insert(convex.end(),std::make_move_iterator(other.begin()),std::make_move_iterator(other.end()));
   HandObjectPartsTrace trace;auto frames=prepare_hand_convex_parts(convex,T,{},object_options,&trace);
   const double grow=.001*(2.+std::max(0.,hand_options.preparation.sequence.solve.cost.delta_max_mm-2.));
   inflate_floating_obstacles(frames,trace,count,object_options.max_planes,grow);
   const auto prior=out.hands[side].q;
   out.hands[side]=run_hand_pipeline(hand,scene.human,scene.contact,thumb,hand_options,frames,nullptr,nullptr,nullptr,nullptr,{},nullptr,&prior);
   const char*key=side?"left_hand_solve_s":"right_hand_solve_s";
   out.timing.set(key,umr::Value::floating(number(out.timing,key)+seconds(pass_start)));
  }
  const std::array<Matrix,2> coupled={out.hands[0].q,out.hands[1].q};
  const auto after=floating_hand_overlap(evaluator,combined,body.bindings(),floating_geometry.solver.joint_names,coupled);
  for(const char*side:{"right","left"}){out.diagnostics.set(std::string(side)+"_hand_hand_max_mm_independent",umr::Value::floating(1000.*overlap.maxCoeff()));out.diagnostics.set(std::string(side)+"_hand_hand_max_mm",umr::Value::floating(1000.*after.maxCoeff()));}
 }
 for(int side=0;side<2;++side)out.diagnostics.set(side?"left_hand_feasible_frames":"right_hand_feasible_frames",
  hoi_hand_feasible_frames(out.hands[side],hand_options.variant=="keypoints"||hand_options.variant=="interaction_mesh"));
 const auto scene_start=Clock::now();const auto human=configure_human_frames(input.body,body.robot(),body.normalized_config(),combined.humanoid,body.settings());
 if(!human.clip)throw std::invalid_argument("HOI human scale not configured");
 HumanObjectRobot hr;
 Eigen::VectorXd zero=Eigen::VectorXd::Zero(body.robot().nq());zero[2]=number(combined.humanoid,"default_base_height");zero[3]=1.;const auto zero_pose=body.robot().forward(zero);
 const auto& leg_chains=value(value(value(body.normalized_config(),"scaling"),"leg"),"robot");
 auto chain_point=[&](const umr::Value&entry){Vec3 p=Vec3::Zero();if(entry.kind==umr::Value::Kind::String)return Vec3(body.robot().frame(zero_pose,entry.text).topRightCorner<3,1>());if(entry.items.empty())throw std::invalid_argument("HOI empty robot chain point");for(const auto&n:entry.items)p+=body.robot().frame(zero_pose,n.text).topRightCorner<3,1>();return Vec3(p/double(entry.items.size()));};
 if(leg_chains.items.empty())throw std::invalid_argument("HOI empty robot leg chains");
 hr.leg_length=0.;for(const auto&chain:leg_chains.items){double length=0.;for(size_t j=1;j<chain.items.size();++j)length+=(chain_point(chain.items[j])-chain_point(chain.items[j-1])).norm();hr.leg_length+=length;}hr.leg_length/=double(leg_chains.items.size());
 hr.ankle_height=number(combined.humanoid,"ankle_height");hr.left_hand_mirror=combined.hand_mirror;
 for(const auto&v:value(value(body.normalized_config(),"floor"),"human_ankles").items)hr.human_ankles.push_back(v.text);
 // HumanObjectRobot's default ankle pair is replaced by the configured pair.
 if(hr.human_ankles.size()>2)hr.human_ankles.erase(hr.human_ankles.begin(),hr.human_ankles.begin()+2);
 ObjectGeometry geometry(input.object);const auto object_options=hoi_object_options(cfg);
 std::array<HumanObjectHand,2> hands;std::array<Matrix,2>floating;
 for(int side=0;side<2;++side){floating[side]=out.hands[side].q;std::vector<unsigned char>contact(T);if(out.hands[side].anchors.size()!=T)throw std::invalid_argument("HOI measured anchor frame count");for(size_t t=0;t<T;++t)for(const auto&a:out.hands[side].anchors[t])contact[t]|=a.active;hands[side]={floating[side],input.hands[side].vertices,std::move(contact)};}
 out.human_targets=human_object_targets(input.body,geometry,hands,hr,head,{},object_options);
 out.timing.set("scene_solve_s",umr::Value::floating(seconds(scene_start)));const auto prep=Clock::now();
 out.meta.set("method",umr::Value::string("hand_first"));umr::Value scene_meta=umr::Value::object(),offset=umr::Value::array();for(int k=0;k<3;++k)offset.items.push_back(umr::Value::floating(out.human_targets.scene.offset[k]));scene_meta.set("scale",umr::Value::floating(out.human_targets.scene.scale));scene_meta.set("offset",offset);out.meta.set("scene_map",scene_meta);
 out.meta.set("object_placement",umr::Value::string("lowest point and horizontal centre mapped by the scene map; real size; human orientation"));out.meta.set("body_config",std::filesystem::path(value(cfg,"body_config").text).extension().empty()?umr::Value::string("locomotion/"+value(cfg,"body_config").text+".json"):value(body.normalized_config(),"path"));out.meta.set("hand",value(cfg,"hand"));out.meta.set("preset",value(cfg,"preset"));
 umr::Value params=umr::Value::object();params.set("leg_scale",umr::Value::floating(out.human_targets.scene.scale));params.set("upper_scale",umr::Value::floating(out.human_targets.scene.scale));params.set("floor_dz",umr::Value::floating(-out.human_targets.scene.offset.z()));params.set("human_leg",{});params.set("human_upper",{});params.set("human_ankle_height",umr::Value::floating(out.human_targets.ankle_height));out.meta.set("clip_params",params);
 auto settings=cfg;for(const char*key:{"object_parts","object_parts_arctic","object_parts_humoto"})settings.entries.erase(std::remove_if(settings.entries.begin(),settings.entries.end(),[&](const auto&e){return e.first==key;}),settings.entries.end());out.meta.set("settings",settings);

 const bool articulated=input.object.parts.size()>1;Mat3 torso_offset=Mat3::Identity();
 const auto&cf=value(body.normalized_config(),"frames");bool found=false;
 for(size_t j=0;j<cf.items.size();++j)if(value(cf.items[j],"robot").text==body.bindings().torso_link){torso_offset=human.prepared.targets.at(j).rotation_offset;found=true;break;}
 if(!found)throw std::invalid_argument("HOI torso rotation target missing");
 auto hand_geometry=derive_hand_production_geometry(hand);
 auto targets=make_hoi_body_targets(input.body,out.human_targets,floating,combined,hand_geometry.solver.joint_names,body.robot().joint_order(),body.settings().lower,body.settings().upper,torso_offset,cfg,avoidance.lift_weight(geometry.clip()),articulated);
 auto frames=body.frames(targets.raw);const std::string mode=value(cfg,"finger_mode").text;
 bool open_cavity=input.meta.find("object_open_cavity")&&input.meta.find("object_open_cavity")->truth();
 std::optional<HandCavitySolid> solid;
 if(!articulated&&!out.hands[0].metric_solids.empty()&&out.hands[0].metric_solids[0]){solid=out.hands[0].metric_solids[0];open_cavity=true;}
 if(scenes[0].contact.bodies.size()!=input.object.parts.size())throw std::invalid_argument("HOI raw mesh/part order mismatch");
 HandPoints hand_local;
 if(open_cavity&&!articulated&&mode!="frozen"&&!solid){const auto&poses=scenes[0].contact.bodies[0].poses;
  for(size_t t=0;t<T;++t){Pose p=poses.empty()?Pose::Identity():poses.at(poses.size()==1?0:t);for(const auto&v:input.hands[0].vertices[t]){Vec3 d=v-p.topRightCorner<3,1>(),local;for(int j=0;j<3;++j)local[j]=(p(0,j)*d[0]+p(1,j)*d[1])+p(2,j)*d[2];hand_local.push_back(local);}}
 }
 auto pieces=prepare_hoi_object_pieces(scenes[0].contact.bodies,open_cavity,mode!="frozen",hand_local,pad_cavity_depth_mm,int(number(cfg,"object_max_planes")),solid);
 std::optional<HoiPadGeometry> pad_geometry;std::optional<HoiPadSelection> pads;
 if(mode!="frozen"){
  pad_geometry=prepare_hoi_pad_geometry(body.robot(),body.bindings(),body.settings().sphere_collision,frames,input.object,number(cfg,"object_max_planes"),pieces.pads);
  std::array<std::vector<Pose>,2> p;Matrix contact(T,2),blend(T,2);std::vector<double>radii;
  for(int sd=0;sd<2;++sd){p[sd]=out.human_targets.object.hands[sd].smoothed;contact.col(sd)=out.human_targets.object.hands[sd].contact_blend;blend.col(sd)=out.human_targets.object.hands[sd].blend;}
  for(auto&s:pad_geometry->spheres)radii.push_back(s.radius);
  pads=select_hoi_pads(pad_geometry->palm_local,radii,pad_geometry->right_count,p,contact,blend,hoi_world_planes(pad_geometry->planes,pad_geometry->owners,part_poses(geometry.clip())),number(cfg,"joint_pads"),.001*number(cfg,"joint_pad_near_mm"),.001*number(cfg,"joint_pad_far_mm"),number(cfg,"joint_pad_sigma_frames"));
 }
 auto near_palms=[&](){return std::array<std::vector<Pose>,2>{out.human_targets.object.hands[0].near,out.human_targets.object.hands[1].near};};
 auto update_pads=[&](const std::vector<std::vector<Pose>>&parts,bool weights,std::span<const Pose>feedback=std::span<const Pose>{},std::span<const Vec3>hold=std::span<const Vec3>{}){if(pads)attach_hoi_pads(frames,*pads,pad_geometry->spheres,near_palms(),hoi_world_planes(pad_geometry->planes,pad_geometry->owners,parts),feedback,hold,weights);};
 Points delta=out.human_targets.object.delta;ObjectClip clip=geometry.clip();
 update_pads(part_poses(clip,delta),true);
 if(mode=="joint")for(size_t t=0;t<T;++t)for(int sd=0;sd<2;++sd)frames[t].palm_weights[sd]*=1-targets.contact_blend[t][sd]*(1-number(cfg,"joint_palm_scale"));
 const auto head_human=head_human_frames(input.body,head,value(cfg,"topo_head").truth());HeadObjectGeometry head_object=std::move(pieces.head);
 Vector held(T);for(size_t t=0;t<T;++t)held[t]=targets.blend[t].maxCoeff();
 double body_seconds=0,head_resolve_seconds=0;BodyStageDiagnostics body_info;HeadTopologyCallbacks topology;
 topology.solve_body_only=[&](){auto fb=frames;for(auto&f:fb){f.palm_weights.setZero();for(auto&p:f.pads)p.weight=0;}auto t=Clock::now();auto solved=body.solve(fb,input.body.fps,false);out.topology_body_q=solved.q;const double elapsed=seconds(t);body_seconds+=elapsed;out.timing.set("topology_body_solve_s",umr::Value::floating(elapsed));if(number(cfg,"smooth_w_trunk_deg")>0){const auto trunk=body.trunk_rotations(solved.q);for(size_t k=0;k<T;++k)frames[k].trunk_rotations=trunk[k];}return head_robot_frames(body.robot(),solved.q,body.bindings().torso_link);};
 topology.retarget_palms=[&](const Points&d,std::span<const Pose>turn){palms_at(out.human_targets,frames,d,turn);};
 auto topo=avoidance.apply_topology_and_head_turn(clip,head_object,out.human_targets.scene,head_human,torso_offset,delta,held,articulated,topology);clip=std::move(topo.clip);delta=std::move(topo.delta);
 if(topo.topology.offset){out.topology_delta.resize(T,3);for(size_t k=0;k<T;++k)out.topology_delta.row(k)=topo.topology.offset->at(k).transpose();}
 for(const auto&[key,v]:topo.topology.diagnostics)out.diagnostics.set(key,umr::Value::floating(v));
 if(topo.topology.offset){auto xyz=umr::Value{};if(topo.topology.median_xyz_held_mm){xyz=umr::Value::array();for(int j=0;j<3;++j)xyz.items.push_back(umr::Value::floating((*topo.topology.median_xyz_held_mm)[j]));}out.diagnostics.set("topology_offset_mm_median_xyz_held",xyz);}
 update_pads(part_poses(clip,delta),false);out.timing.set("body_prep_s",umr::Value::floating(seconds(prep)-body_seconds));
 auto hw=avoidance.phase_weights(clip,head_human);bool with_head=value(cfg,"head_relation").truth()&&avoidance.geometry()&&hw.size()&&hw.maxCoeff()>0;
 auto t=Clock::now();auto initial_body=body.solve(frames,input.body.fps,!with_head);out.q=std::move(initial_body.q);body_info=std::move(initial_body.info);body_seconds+=seconds(t);
 if(with_head){HeadRelationCallbacks cb;
  cb.update_targets=[&](const Points&d,const std::optional<HeadPin>&pin){palms_at(out.human_targets,frames,d);if(pin)for(size_t k=0;k<T;++k){frames[k].head=pin->torso[k];frames[k].head.topRightCorner<3,1>()=pin->centers[k];frames[k].head_weight=pin->weights[k];}};
  cb.solve=[&](const Points&d,bool changed){update_pads(part_poses(clip,d),false);auto ts=Clock::now();auto solved=changed?body.resolve(frames,input.body.fps,out.q):body.second_pass(frames,input.body.fps,out.q);update_hoi_head_resolve_diagnostics(body_info,solved.info,changed);if(changed)head_resolve_seconds+=solved.info.solve_s;out.q=std::move(solved.q);body_seconds+=seconds(ts);return head_robot_frames(body.robot(),out.q,body.bindings().torso_link);};
  auto current=head_robot_frames(body.robot(),out.q,body.bindings().torso_link);
  std::span<const Mat3>turned;if(topo.accepted_turn)turned=topo.accepted_turn->rotations;
  auto resolved=avoidance.apply_head_relation(clip,head_object,out.human_targets.scene,head_human,current,torso_offset,delta,hw,cb,turned);delta=std::move(resolved.delta);
 }
 auto feedback=[&](){ObjectTrajectoryResult result=out.human_targets.object;result.delta=delta;const auto achieved=body.palm_poses(out.q);std::array<std::vector<Pose>,2>ach;Matrix blend(T,2),contact(T,2);for(int sd=0;sd<2;++sd){for(auto&p:achieved)ach[sd].push_back(p[sd]);blend.col(sd)=result.hands[sd].blend;contact.col(sd)=result.hands[sd].contact_blend;}
  const auto fm=value(cfg,"feedback").text;if(fm!="none"&&fm!="shift")throw std::invalid_argument("HOI invalid feedback mode");
  result.feedback=object_feedback(clip,out.human_targets.scene,articulated||fm=="none"?FeedbackMode::None:FeedbackMode::Shift,ach,near_palms(),blend,delta,contact);
  result.stage1_object=moved(clip.object_poses,delta);result.stage1_parts=part_poses(clip,delta);result.object_poses=result.stage1_object;result.part_poses=result.stage1_parts;
  if(result.feedback){result.object_poses=head_transform_poses(result.feedback->transforms,result.object_poses);for(auto&p:result.part_poses)p=head_transform_poses(result.feedback->transforms,p);}
  result.hold=rest_hold(geometry.clip(),result.object_poses,object_options.rest_speed);if(result.hold){result.object_poses=moved(result.object_poses,result.hold->offsets);for(auto&p:result.part_poses)p=moved(p,result.hold->offsets);if(!result.feedback)result.stage1_parts=result.part_poses;}return result;
 };
 std::optional<ObjectTrajectoryResult> before_track;
 if(value(cfg,"smooth").truth()){
  t=Clock::now();auto sf=frames;for(size_t k=0;k<T;++k)sf[k].palm_weights=targets.palm_weights[k];auto smooth=body.smooth(out.q,sf,body.foot_weights(input.body),input.body.fps);body_info.smooth_s=smooth.info.smooth_s;out.q=std::move(smooth.q);
  if(mode=="joint")out.q=body.smooth_fingers(out.q,input.body.fps);
  if(mode!="frozen"){
   before_track=feedback();for(size_t k=0;k<T;++k){frames[k].fingers_track=frames[k].fingers;if(mode=="joint")for(size_t j=0;j<targets.finger_columns.size();++j)frames[k].fingers_track[j]=out.q(k,7+targets.finger_columns[j]);for(int sd=0;sd<2;++sd)frames[k].palm_weights[sd]=targets.palm_weights[k][sd]*(1-targets.contact_blend[k][sd]*(1-number(cfg,"joint_palm_scale")));}
   std::span<const Pose>f;if(before_track->feedback)f=before_track->feedback->transforms;std::span<const Vec3>h;if(before_track->hold)h=before_track->hold->offsets;update_pads(before_track->part_poses,true,f,h);
  }
  auto tracked=body.track(out.q,frames,input.body.fps);body_info.track_s=tracked.info.track_s;out.q=std::move(tracked.q);
  for(int i=0;i<out.q.rows();++i)for(int j=0;j<body.settings().lower.size();++j)out.q(i,j+7)=std::clamp(out.q(i,j+7),body.settings().lower[j],body.settings().upper[j]);body_seconds+=seconds(t);
 }
 t=Clock::now();out.object=before_track?std::move(*before_track):feedback();out.timing.set("feedback_solve_s",umr::Value::floating(seconds(t)));out.timing.set("body_solve_s",umr::Value::floating(body_seconds));out.timing.set("frames",umr::Value::floating(T));

 auto body_diagnostics=hoi_body_diagnostics(body_info,int(number(cfg,"floor_sphere_rows")));
 for(const auto&[key,v]:body_diagnostics.entries)out.diagnostics.set(key,v);
 if(head_resolve_seconds>0)out.diagnostics.set("body_head_resolve_s",umr::Value::floating(head_resolve_seconds));
 if(pads){auto indices=umr::Value::array();for(int i:pads->sphere_indices)indices.items.push_back(umr::Value::integer(std::to_string(i)));out.diagnostics.set("pad_spheres",std::move(indices));}
 const auto achieved=body.palm_poses(out.q);
 for(int sd=0;sd<2;++sd){const std::string side=sd?"left":"right";std::vector<double>all,contact_error,contact_angle;
  for(size_t k=0;k<T;++k){const double e=1000*(achieved[k][sd].topRightCorner<3,1>()-out.human_targets.object.hands[sd].target[k].topRightCorner<3,1>()).norm();all.push_back(e);if(hands[sd].contact[k]){contact_error.push_back(e);contact_angle.push_back(rotation_degrees(achieved[k][sd],out.human_targets.object.hands[sd].target[k]));}}
  out.diagnostics.set(side+"_palm_err_mm_all_p50",umr::Value::floating(median(all)));
  out.diagnostics.set(side+"_palm_err_mm_contact_p50",contact_error.empty()?umr::Value{}:umr::Value::floating(median(contact_error)));
  out.diagnostics.set(side+"_palm_err_mm_contact_max",contact_error.empty()?umr::Value{}:umr::Value::floating(*std::max_element(contact_error.begin(),contact_error.end())));
  out.diagnostics.set(side+"_palm_err_deg_contact_p50",contact_angle.empty()?umr::Value{}:umr::Value::floating(median(contact_angle)));
  out.diagnostics.set(side+"_palm_err_deg_contact_max",contact_angle.empty()?umr::Value{}:umr::Value::floating(*std::max_element(contact_angle.begin(),contact_angle.end())));
 }
 if(out.object.feedback){out.diagnostics.set("feedback_shift_mm_max",umr::Value::floating(out.object.feedback->shift_mm_max));out.diagnostics.set("feedback_shift_mm_median_held",umr::Value::floating(out.object.feedback->shift_mm_median_held));out.diagnostics.set("feedback_held_frames",umr::Value::integer(std::to_string(out.object.feedback->held_frames)));}
 std::vector<double>offset_error;for(size_t k=0;k<T;++k){Vec3 p=input.object.object_poses[k].topRightCorner<3,1>();offset_error.push_back(1000*(delta[k]-(out.human_targets.scene.point(p)-p)).norm());}auto placement=umr::Value::object();placement.set("median",umr::Value::floating(median(offset_error)));out.meta.set("object_offset_minus_map_mm",placement);
 out.timing.set("body_compile_s",umr::Value::floating(0));out.timing.set("compile_s",umr::Value::floating(0));double solve_seconds=0;for(const char*key:{"scene_solve_s","right_hand_solve_s","left_hand_solve_s","body_prep_s","body_solve_s","feedback_solve_s"})solve_seconds+=number(out.timing,key);out.timing.set("solve_s",umr::Value::floating(solve_seconds));out.timing.set("fps",umr::Value::floating(T/solve_seconds));
 return out;
}
HoiPipelineResult retarget_hoi(const GrabHoiInput&input,const CombinedHoiRobot&combined,BodyStage&body,
 const HandRobotSpec&hand,const HandThumbMap&thumb,const HandPipelineOptions&options,
 const StandardHead&head,const HeadAvoidance&avoidance,const umr::Value&cfg,const NativeHeadEvaluator&evaluator,double pad_cavity_depth_mm){
 return retarget_impl(input,grab_hand_scenes(input),combined,body,hand,thumb,options,head,avoidance,cfg,evaluator,pad_cavity_depth_mm,{"object"});
}
HoiPipelineResult retarget_hoi(const NativeHoiInput&input,const CombinedHoiRobot&combined,BodyStage&body,
 const HandRobotSpec&hand,const HandThumbMap&thumb,const HandPipelineOptions&options,
 const StandardHead&head,const HeadAvoidance&avoidance,const umr::Value&cfg,const NativeHeadEvaluator&evaluator,double pad_cavity_depth_mm){
 if(!input.body)throw std::invalid_argument("HOI full-body cascade requires the dataset's actual body motion");
 GrabHoiInput common;common.body=input.body->motion;common.body_params=input.body->parameters;
 common.object=input.object;common.object_mesh=input.object_mesh;common.source_frames=input.source_frames;common.meta=input.metadata;
 for(int side=0;side<2;++side){common.hands[side]=input.hands[side].world;common.rest_hands[side]=input.hands[side].rest;}
 auto scenes=native_hoi_hand_scenes(input);
 auto opt=options;opt.articulated_object=input.object.parts.size()>1;
 std::vector<std::string>names;for(auto id:input.selected_bodies)names.push_back(input.raw_bodies.at(id).name);
 return retarget_impl(common,std::move(scenes),combined,body,hand,thumb,opt,head,avoidance,cfg,evaluator,pad_cavity_depth_mm,names);
}

}
