#include "body_stage.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <bit>
using namespace htmr::emr;using namespace htmr::emr::hoi;using Json=nlohmann::json;
Matrix matrix(const Json&v){Matrix a(v.size(),v.empty()?0:v[0].size());for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j)a(i,j)=v[i][j].get<double>();return a;}
Vector vector(const Json&v){Vector a(v.size());for(int i=0;i<a.size();++i)a[i]=v[i].get<double>();return a;}
int main(int argc,char**argv){try{if(argc<4)throw std::invalid_argument("fixture config-root assets-root [--tolerance]");std::ifstream f(argv[1]);Json ref;f>>ref;bool tolerance=argc>4&&std::string(argv[4])=="--tolerance";size_t total=0,diff=0,bad=0;double worst=0;
 auto check=[&](const std::string&name,const Matrix&a,const Matrix&b){if(a.rows()!=b.rows()||a.cols()!=b.cols())throw std::runtime_error(name+" shape mismatch");size_t count=0;double max=0;for(int row=0;row<a.rows();++row)for(int col=0;col<a.cols();++col){++total;double error=std::abs(a(row,col)-b(row,col));if(!std::isfinite(a(row,col))||!std::isfinite(b(row,col)))++bad;if(std::bit_cast<uint64_t>(a(row,col))!=std::bit_cast<uint64_t>(b(row,col))){++diff;if(!count)std::cout<<name<<" first["<<row<<","<<col<<"] "<<std::hexfloat<<a(row,col)<<" vs "<<b(row,col)<<std::defaultfloat<<"\n";++count;}if(error>2e-8*(1+std::abs(b(row,col))))++bad;max=std::max(max,error);worst=std::max(worst,error);}std::cout<<name<<" values="<<a.size()<<" differences="<<count<<" max="<<max<<'\n';};
 auto&nf=ref["normal"];auto a=body_normal(matrix(nf["J"]),vector(nf["w"]),vector(nf["r"]));check("normal.H",a.H,matrix(nf["H"]));check("normal.g",a.g,vector(nf["g"]));std::vector<unsigned char>on{1,0,1,1,0};auto b=body_active_rows(matrix(nf["J"]),on,3.1,vector(nf["r"]));check("active.H",b.H,matrix(nf["Ha"]));check("active.g",b.g,vector(nf["ga"]));
 if(ref.contains("smooth_normals")){int c=0;for(const auto&case_:ref["smooth_normals"]){if(case_["r"].is_null())continue;for(size_t t=0;t<case_["J"].size();++t){auto v=body_normal(matrix(case_["J"][t]),vector(case_["w"][t]),vector(case_["r"][t]));check("smooth_normal.H"+std::to_string(c),v.H,matrix(case_["H"][t]));check("smooth_normal.g"+std::to_string(c++),v.g,vector(case_["g"][t]));}}}
 if(ref.contains("smooth_active")){int c=0;for(const auto&case_:ref["smooth_active"]){for(size_t t=0;t<case_["J"].size();++t){std::vector<unsigned char>on;for(auto b:case_["on"][t])on.push_back(b.get<bool>());auto v=body_active_rows(matrix(case_["J"][t]),on,case_["w"].get<double>(),vector(case_["r"][t]));check("smooth_active.H"+std::to_string(c),v.H,matrix(case_["H"][t]));check("smooth_active.g"+std::to_string(c++),v.g,vector(case_["g"][t]));}}}
 if(ref.contains("integration")){int c=0;for(const auto&case_:ref["integration"]){Matrix input=matrix(case_["q"]),v=matrix(case_["v"]),out(input.rows(),input.cols());for(int t=0;t<input.rows();++t)out.row(t)=integrate_quaternion_base(input.row(t).transpose(),v.row(t).transpose(),1.).transpose();check("smooth_integration"+std::to_string(c++),out,matrix(case_["out"]));}}
 std::filesystem::path config_root=argv[2];auto composed=compose_hoi_robot(config_root/"robots/unitree_g1_sharpa_wave.json",config_root,argv[3]);RunnerOptions ro;ro.config_root=config_root;auto config=umr::parse_json(ref["config"].dump());BodyStage stage(ro,composed,config);auto normalized=Json::parse(stage.normalized_config().json());auto expected=ref["normalized"];normalized.erase("path");expected.erase("path");if(normalized!=expected){std::ofstream out(std::string(argv[1])+".native-config.json");out<<normalized.dump(2);throw std::runtime_error("original normalized config mismatch");}

 if(ref.contains("raw_preprocessing")){
  const auto&r=ref["raw_preprocessing"];const auto&h=r["human"];
  BodyStageRawInput raw;auto&m=raw.body;m.human_model=h["human_model"];
  m.fps=h["fps"];m.rest_ground=h["rest_ground"];m.floor_z=h["floor_z"];
  m.joint_names=h["joint_names"].get<std::vector<std::string>>();m.parents=h["parents"].get<std::vector<int>>();
  m.rest_up=matrix(h["rest_up"]);m.meta=umr::parse_json(h["meta"].dump());
  for(const auto&v:h["positions"])m.positions.push_back(matrix(v));
  for(const auto&v:h["rotations"])m.rotations.push_back(matrix(v));
  for(const auto&v:h["rest_positions"])m.rest_positions.push_back(matrix(v));
  raw.params.scale={h["scale"][0],h["scale"][1],h["scale"][2]};
  raw.params.human_leg=h["human_sizes"][0];raw.params.human_upper=h["human_sizes"][1];raw.params.human_ankle=h["human_sizes"][2];
  raw.targets.resize(m.num_frames());
  BodyStage raw_stage(ro,composed,umr::parse_json(r["config"].dump()));
  auto processed=raw_stage.frames(raw);
  for(size_t t=0;t<processed.size();++t)for(size_t k=0;k<processed[t].body.targets.size();++k){
   const auto&target=processed[t].body.targets[k];auto label="raw_preprocess["+std::to_string(t)+","+std::to_string(k)+"]";
   check(label+".position",target.position,vector(r["frame_pos"][t][k]));
   check(label+".rotation",target.rotation,matrix(r["frame_rmat"][t][k]));
  }
 }
 Matrix q=matrix(ref["q"]);if(ref.contains("full_smooth_channels")){auto trunk=stage.trunk_rotations(q);for(int t=0;t<q.rows();++t)for(int k=0;k<2;++k)check("trunk["+std::to_string(t)+","+std::to_string(k)+"]",trunk.at(t)[k],matrix(ref["full_smooth_channels"]["trunk_rmat"][t][k]));}std::vector<BodyStageFrame>frames(q.rows());for(int t=0;t<q.rows();++t){auto&fr=frames[t];fr.body.contact=Vector::Zero(2);for(size_t k=0;k<ref["frame_pos"][t].size();++k){HumanPose target;target.position=vector(ref["frame_pos"][t][k]);target.rotation=matrix(ref["frame_rmat"][t][k]);fr.body.targets.push_back(target);}for(int side=0;side<2;++side)fr.palms[side]=matrix(ref["palms"][t][side]);fr.palm_weights<<.7,.9;fr.fingers.resize(stage.bindings().finger_joints.size());for(int k=0;k<fr.fingers.size();++k)fr.fingers[k]=q(t,stage.bindings().finger_joints[k]+7);}
 auto rows=stage.linearize(q.row(0).transpose(),frames[0]);if(ref.contains("task_rows")){check("tasks.J",rows.tasks.J,matrix(ref["task_rows"]["J"]));check("tasks.desired",rows.tasks.desired,vector(ref["task_rows"]["desired"]));check("tasks.weight",rows.tasks.weight,vector(ref["task_rows"]["weight"]));}check("qp.P",rows.reduced.qp.P,matrix(ref["rows"]["P"]));check("qp.c",rows.reduced.qp.c,vector(ref["rows"]["c"]));check("qp.G",rows.reduced.qp.G,matrix(ref["rows"]["G"]));check("qp.h",rows.reduced.qp.h,vector(ref["rows"]["h"]));check("qp.cost",Vector::Constant(1,rows.reduced.cost),Vector::Constant(1,ref["rows"]["cost"].get<double>()));
 Matrix fw(q.rows(),2);fw.col(0).setConstant(.4);fw.col(1).setConstant(.8);auto smooth=stage.smooth(q,frames,fw,30.);
 if(!smooth.info.smooth_s||*smooth.info.smooth_s<=0||smooth.info.solve_s!=*smooth.info.smooth_s)throw std::runtime_error("smooth timing missing/inconsistent");check("smooth",smooth.q,matrix(ref["smooth"]));check("finger_smooth",stage.smooth_fingers(q,30.),matrix(ref["finger_smooth"]));
 if(ref.contains("pass1")){
 // original.json pass1 was produced by a direct jax.jit(lax.scan) whose
 // closure contains dt=1/30. pass2/track use original production ScanProgram
 // with dt as a runtime argument. Keep those original contexts separate.
 auto direct_config=config;direct_config.set("native_scan_compilation_context",umr::Value::string("constant_dt"));
 BodyStage direct_scan(ro,composed,direct_config);auto solved=direct_scan.solve(frames,30.,false);
 // Initialize the production instance's collision-pair state independently.
 auto production=stage.solve(frames,30.,false);
 if(!production.info.pass1_s||!production.info.select_s||!production.info.init_iters||production.info.pass2_s||*production.info.pass1_s<=0||*production.info.select_s<0||production.info.solve_s<*production.info.pass1_s+*production.info.select_s||*production.info.init_iters!=production.info.initialization_iterations+production.info.second_initialization_iterations)throw std::runtime_error("pass1 timing/count missing/inconsistent");
 if(production.info.broad_pairs<production.info.selected_pairs)throw std::runtime_error("broad pair count missing");
 // Exercise combined diagnostics, including preservation of pass1 fields.
 BodyStage combined_stage(ro,composed,config),split_stage(ro,composed,config);
 auto split_one=split_stage.solve(frames,30.,false);auto split_two=split_stage.second_pass(frames,30.,split_one.q);
 auto combined=combined_stage.solve(frames,30.,true);
 check("combined_passes",combined.q,split_two.q);
 if(!combined.info.pass1_s||!combined.info.select_s||combined.info.init_iters!=split_one.info.init_iters||combined.info.init_iters_pass2!=split_two.info.init_iters_pass2||combined.info.pass2_s.has_value()!=split_two.info.pass2_s.has_value()||combined.info.solve_s<*combined.info.pass1_s+*combined.info.select_s)throw std::runtime_error("combined pass diagnostics lost");
 if(ref.contains("production_pass1"))check("production_pass1",production.q,matrix(ref["production_pass1"]));check("pass1",solved.q,matrix(ref["pass1"]));auto mask=stage.select_pairs(solved.q);auto expected_mask=ref["selected_mask"].get<std::vector<unsigned char>>();if(mask!=expected_mask)throw std::runtime_error("selected link-pair mask mismatch");if(solved.info.initialization_iterations+solved.info.second_initialization_iterations!=ref["pass1_initialization_iterations"].get<int>())throw std::runtime_error("initialization iteration count mismatch");std::cout<<"initialization iterations="<<solved.info.initialization_iterations+solved.info.second_initialization_iterations<<" original="<<ref["pass1_initialization_iterations"]<<'\n';
 if(ref.contains("self_rows")){auto sr=stage.linearize(q.row(0).transpose(),frames[0],true);int m=ref["self_rows"]["h"].size();check("self.G",sr.reduced.qp.G.bottomRows(m),matrix(ref["self_rows"]["G"]));check("self.h",sr.reduced.qp.h.tail(m),vector(ref["self_rows"]["h"]));}
 if(ref.contains("pass2")){auto two=stage.second_pass(frames,30.,solved.q);
 if(!two.info.pass2_s||!two.info.init_iters_pass2||two.info.pass1_s||two.info.solve_s!=*two.info.pass2_s||*two.info.pass2_s<=0)throw std::runtime_error("pass2 timing/count missing/inconsistent");check("pass2",two.q,matrix(ref["pass2"]));auto tracked=stage.track(matrix(ref["smooth"]),frames,30.);
 if(!tracked.info.track_s||*tracked.info.track_s<=0||tracked.info.solve_s!=*tracked.info.track_s)throw std::runtime_error("track timing missing/inconsistent");check("track",tracked.q,matrix(ref["track"]));}
 }
 if(ref.contains("full_smooth")){BodyStage full(ro,composed,umr::parse_json(ref["full_smooth_config"].dump()));auto fs=frames;auto&ch=ref["full_smooth_channels"];for(int t=0;t<q.rows();++t){auto&f=fs[t];f.hip_xy=vector(ch["hip_xy"][t]);f.knee_flex=vector(ch["knee_flex"][t]);f.head_still_human=vector(ch["head_still_human"][t]);f.head_still_weight=ch["head_still_w"][t];f.head.topRightCorner<3,1>()=vector(ch["head_pos"][t][0]);f.head_weight=ch["head_w"][t][0];f.elbow_torso=matrix(ch["elbow_torso_h"][t]);f.elbow_weights=vector(ch["elbow_w"][t]);f.arm_direction_weights2=vector(ch["arm_dir_w2"][t]);std::array<Vec3,2>ed;std::array<Mat3,2>tr;std::array<std::array<Vec3,2>,2>ad;for(int k=0;k<2;++k){ed[k]=vector(ch["elbow_dir_h"][t][k]);tr[k]=matrix(ch["trunk_rmat"][t][k]);for(int b=0;b<2;++b)ad[k][b]=vector(ch["arm_dir"][t][k][b]);}f.elbow_directions=ed;f.trunk_rotations=tr;f.arm_directions=ad;}check("full_smooth",full.smooth(q,fs,fw,30.).q,matrix(ref["full_smooth"]));}


 if(ref.contains("free_finger_cases"))for(const auto&x:ref["free_finger_cases"]){
  BodyStage joint_stage(ro,composed,umr::parse_json(x["config"].dump()));const auto&r=x["ref"];BodyStageFrame fr;
  fr.body.contact=vector(r["contact"]);for(size_t k=0;k<r["frame_pos"].size();++k)fr.body.targets.push_back({vector(r["frame_pos"][k]),matrix(r["frame_rmat"][k])});
  for(int k=0;k<2;++k){fr.palms[k].topRightCorner<3,1>()=vector(r["palm_pos"][k]);fr.palms[k].topLeftCorner<3,3>()=matrix(r["palm_rmat"][k]);}
  fr.palm_weights=vector(r["palm_w"]);fr.head.topRightCorner<3,1>()=vector(r["head_pos"][0]);fr.head.topLeftCorner<3,3>()=matrix(r["head_rmat"][0]);fr.head_weight=r["head_w"][0];
  fr.fingers=vector(r["fingers"]);fr.fingers_track=vector(r["fingers_track"]);
  for(size_t k=0;k<r["pad_frame"].size();++k)fr.pads.push_back({x["pad_links"][k],vector(r["pad_local"][k]),vector(r["pad_target"][k]),r["pad_w"][k]});
  for(const auto&part:r["obj_planes"])fr.object_planes.push_back(matrix(part));
  auto rows=joint_stage.linearize(vector(x["q"]),fr,false,true,vector(r["fingers_prev"]));
  // Keep original compiled task rows and eager assembled QP contexts explicit.
  check("free.compiled_tasks.J",rows.tasks.J,matrix(x["compiled_tasks"]["J"]));
  check("free.compiled_tasks.desired",rows.tasks.desired,vector(x["compiled_tasks"]["desired"]));
  check("free.compiled_tasks.weight",rows.tasks.weight,vector(x["compiled_tasks"]["weight"]));
  check("free.eager_qp.P",rows.reduced.qp.P,matrix(x["rows"]["P"]));
  check("free.eager_qp.c",rows.reduced.qp.c,vector(x["rows"]["c"]));
  check("free.eager_qp.G",rows.reduced.qp.G,matrix(x["rows"]["G"]));
  check("free.eager_qp.h",rows.reduced.qp.h,vector(x["rows"]["h"]));
  check("free.eager_qp.cost",Vector::Constant(1,rows.reduced.cost),Vector::Constant(1,x["rows"]["cost"]));
  if(x.contains("finger_smooth_cases"))for(const auto&c:x["finger_smooth_cases"])check("free.smooth_finger_shapes",joint_stage.smooth_fingers(matrix(c["input"]),c["fps"]),matrix(c["output"]));
  if(x.contains("pass1")){std::vector<BodyStageFrame>frames(x["pass1"].size(),fr);auto result=joint_stage.solve(frames,30.,false);check("free.pass1",result.q,matrix(x["pass1"]));
   if(result.info.init_iters!=int(x["pass1_info"]["init_iters"].get<double>()))throw std::runtime_error("free initialization iterations");
   if(result.info.broad_pairs!=x["pass1_info"]["sc_link_pairs_broad"].get<int>()||result.info.selected_pairs!=x["pass1_info"]["sc_link_pairs"].get<int>())throw std::runtime_error("free pair diagnostics");
   if(x.contains("track"))check("free.track",joint_stage.track(matrix(x["track_input"]),frames,30.).q,matrix(x["track"]));
   if(x.contains("second_pass")){
    BodyStage staged(ro,composed,umr::parse_json(x["config"].dump()));auto first=staged.solve(frames,30.,false);
    auto second=staged.second_pass(frames,30.,first.q);check("free.second_pass",second.q,matrix(x["second_pass"]));
    if(x["second_pass_info"].contains("init_iters_pass2")&&second.info.init_iters_pass2!=int(x["second_pass_info"]["init_iters_pass2"].get<double>()))throw std::runtime_error("free pass2 iterations");
    if(x.contains("resolve")){auto resolved=staged.resolve(frames,30.,second.q);check("free.resolve",resolved.q,matrix(x["resolve"]));
     if(resolved.info.resolve_passes!=x["resolve_info"]["resolve_passes"].get<int>())throw std::runtime_error("free resolve passes");}
   }
   if(x.contains("smooth_fingers"))check("free.smooth_fingers",joint_stage.smooth_fingers(matrix(x["smooth_fingers_input"]),30.),matrix(x["smooth_fingers"]));
  }
 }
 std::cout<<"TOTAL "<<total<<" differences="<<diff<<" beyond_tolerance="<<bad<<" max="<<worst<<'\n';return bad||(!tolerance&&diff)?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
