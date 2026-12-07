#include "pipeline.hpp"
#include "emr/config/config.hpp"
#include "motion.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
int main(int argc,char**argv){try{if(argc<3)return 2;bool dump_rows=false;std::filesystem::path body_models,trace_path;std::size_t dump_count=static_cast<std::size_t>(-1);
 for(int i=3;i<argc;++i){std::string arg=argv[i];if(arg=="rows"||arg=="--rows")dump_rows=true;else if(arg=="--body-models"&&i+1<argc)body_models=argv[++i];else if(arg=="--trace"&&i+1<argc)trace_path=argv[++i];else if(arg=="--dump-count"&&i+1<argc)dump_count=std::stoull(argv[++i]);else throw std::invalid_argument("unknown/incomplete checkpoint option: "+arg);}
 std::filesystem::path root=argv[1];std::ifstream f(root/"configs/emr/robots/unitree_g1.json");auto robot=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));std::vector<std::string>names;for(auto&[n,v]:robot.find("joint_to_child")->entries)names.push_back(n);auto r=htmr::emr::RobotKinematics::from_urdf((root/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf").string(),names);auto m=htmr::emr::load_motion_npz(argv[2],body_models);auto config=htmr::emr::load_locomotion_config("locomotion/"+m.human_model+"_to_unitree_g1.json",root/"configs/emr");auto geometry=htmr::emr::resolve_geometry_assets(r,config,robot,root/"configs/emr");auto settings=htmr::emr::configure_engine(r,config,robot,m.fps,geometry);auto options=htmr::emr::configure_human_frames(m,r,config,robot,settings);auto frames=htmr::emr::frames_from_human(m,options);std::cout<<std::setprecision(17);for(std::size_t fi=0;fi<std::min(frames.size(),dump_count);++fi){auto&frame=frames[fi];for(auto&t:frame.targets){for(auto v:t.position)std::cout<<v<<' ';for(int i=0;i<3;++i)for(int j=0;j<3;++j)std::cout<<t.rotation(i,j)<<' ';}for(auto v:frame.contact)std::cout<<v<<' ';if(frame.root_velocity)for(auto v:*frame.root_velocity)std::cout<<v<<' ';std::cout<<'\n';}
 Eigen::VectorXd q=Eigen::VectorXd::Zero(r.nq());q.head(3)=frames[0].targets.at(options.prepared.root).position;q.segment(3,4)=htmr::emr::frax_matrix_quaternion(frames[0].targets.at(options.prepared.root).rotation);auto l=htmr::emr::linearize_frame(r,q,frames[0],settings);
 auto matrix=[](const Eigen::MatrixXd&a){for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j)std::cout<<a(i,j)<<' ';std::cout<<'\n';};matrix(q);matrix(l.qp.P);matrix(l.qp.c);matrix(l.qp.G);matrix(l.qp.h);std::cout<<l.cost<<'\n';
 if(!trace_path.empty()){
  std::ofstream trace(trace_path,std::ios::binary);if(!trace)throw std::runtime_error("cannot open convergence trace");
  std::uint64_t header[4]={0,static_cast<std::uint64_t>(r.nq()),static_cast<std::uint64_t>(r.nv()),static_cast<std::uint64_t>(l.qp.G.rows())};trace.write(reinterpret_cast<const char*>(header),sizeof(header));
  auto write=[&](const Eigen::MatrixXd&a){for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j){double v=a(i,j);trace.write(reinterpret_cast<const char*>(&v),8);}};
  htmr::emr::Linearize linearize=[&](const Eigen::VectorXd&current){auto qp=htmr::emr::linearize_frame(r,current,frames[0],settings);write(current);write(qp.qp.P);write(qp.qp.c);write(qp.qp.G);write(qp.qp.h);trace.write(reinterpret_cast<const char*>(&qp.cost),8);++header[0];return qp;};
  htmr::emr::State state{q,{Eigen::VectorXd::Zero(r.nv()),Eigen::VectorXd::Zero(l.qp.A.rows()),Eigen::VectorXd::Zero(l.qp.G.rows())}};
  double max_gain=std::max(settings.gain,settings.limit_gain);
  if(!settings.floor_spheres.empty()||!settings.floor_points.empty()||!settings.body_points.empty())max_gain=std::max(max_gain,settings.floor_gain);
  if(!settings.capsule_pairs.empty()||!settings.sphere_collision.pairs.empty())max_gain=std::max(max_gain,settings.collision_gain);
  if(!settings.feet.empty()&&settings.no_slip.plant_weight>0)max_gain=std::max(max_gain,settings.no_slip.plant_gain);
  auto result=htmr::emr::converge(state,linearize,htmr::emr::integrate_quaternion_base,settings.trajectory.converge_max_iters,1./max_gain,settings.trajectory.converge_tol,settings.trajectory.qp);
  trace.seekp(0);trace.write(reinterpret_cast<const char*>(header),sizeof(header));
  std::cerr<<"convergence trace: "<<header[0]<<" QPs, "<<result.iterations<<" iterations\n";
 }

 if(dump_rows){
  const auto pose=r.forward(q);std::vector<htmr::emr::TrackedFrame> tracked;
  for(std::size_t i=0;i<settings.tracks.size();++i){auto tf=r.frame(pose,settings.tracks[i].link);auto J=r.jacobian(pose,settings.tracks[i].link);htmr::emr::TrackedFrame t;t.position=tf.topRightCorner<3,1>();t.rotation=tf.topLeftCorner<3,3>();t.target=frames[0].targets[i].position;t.target_rotation=frames[0].targets[i].rotation;t.Jv=J.topRows(3);t.Jw=J.bottomRows(3);t.gain_position=t.gain_rotation=settings.gain;t.weight_position=settings.tracks[i].position_weight;t.weight_rotation=settings.tracks[i].rotation_weight;tracked.push_back(std::move(t));}
  auto t=htmr::emr::frame_task(tracked);matrix(t.J);matrix(t.desired);matrix(t.weight);
  if(!settings.feet.empty()){
   std::vector<htmr::emr::FootPoint> points;
   for(const auto& foot:settings.feet){Eigen::Vector3d world=r.point_position(pose,foot.link,foot.point);points.push_back({world.z(),foot.foot,r.jacobian(pose,foot.link,foot.point).topRows(3)});}
   auto foot_rows=htmr::emr::no_slip(points,frames[0].contact,settings.no_slip);matrix(foot_rows.J);matrix(foot_rows.desired);matrix(foot_rows.weight);
  }
  if(options.clip){const auto&cp=*options.clip;Eigen::VectorXd values(6);values<<cp.scale.leg,cp.scale.upper,cp.scale.drop,cp.human_leg,cp.human_upper,cp.human_ankle;matrix(values);}
 }

}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
