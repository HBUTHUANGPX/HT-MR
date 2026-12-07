#include "body_stage.hpp"
#include "htmr/emr/preprocess.hpp"
#include "numpy_gaussian.hpp"
#include "emr/locomotion/joint_limits.hpp"
#include <Eigen/Cholesky>
#include <fstream>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <map>
#include <numeric>
#include <numbers>
#include <set>
#include <stdexcept>
#ifdef HTMR_HOI_BODY_NUMPY
extern "C" void scipy_cblas_dgemm64_(int,int,int,int64_t,int64_t,int64_t,double,const double*,int64_t,const double*,int64_t,double,double*,int64_t);
extern "C" void scipy_cblas_dgemv64_(int,int,int64_t,int64_t,double,const double*,int64_t,const double*,int64_t,double,double*,int64_t);
#endif
extern "C" void htmr_emr_scipy_dpbsv_(const char*,const int*,const int*,const int*,double*,const int*,double*,const int*,int*);
namespace htmr::emr::hoi {
namespace {
using BodyClock=std::chrono::steady_clock;
double elapsed(BodyClock::time_point start){return std::chrono::duration<double>(BodyClock::now()-start).count();}
void require(bool ok,const char* what){if(!ok)throw std::invalid_argument(what);}
double number(const umr::Value&v){return v.kind==umr::Value::Kind::Float?v.real:std::stod(v.text);}
double opt(const umr::Value&v,const char*k,double fallback){auto p=v.find(k);return p&&p->kind!=umr::Value::Kind::Null?number(*p):fallback;}
bool flag(const umr::Value&v,const char*k,bool fallback){auto p=v.find(k);return p&&p->kind!=umr::Value::Kind::Null?p->truth():fallback;}
std::string word(const umr::Value&v,const char*k,const std::string&fallback){auto p=v.find(k);return p&&p->kind!=umr::Value::Kind::Null?p->text:fallback;}
Matrix cols(const Matrix&a,std::span<const int> ids){Matrix b(a.rows(),ids.size());for(size_t j=0;j<ids.size();++j)b.col(j)=a.col(ids[j]);return b;}
Vector entries(const Vector&a,std::span<const int> ids){Vector b(ids.size());for(size_t j=0;j<ids.size();++j)b[j]=a[ids[j]];return b;}
void append(TaskRows&a,const TaskRows&b){auto n=a.J.rows();a.J.conservativeResize(n+b.J.rows(),Eigen::NoChange);a.desired.conservativeResize(n+b.J.rows());a.weight.conservativeResize(n+b.J.rows());a.J.bottomRows(b.J.rows())=b.J;a.desired.tail(b.J.rows())=b.desired;a.weight.tail(b.J.rows())=b.weight;}
void append(ConstraintRows&a,const ConstraintRows&b){auto n=a.G.rows();a.G.conservativeResize(n+b.G.rows(),Eigen::NoChange);a.h.conservativeResize(n+b.G.rows());a.penalty.conservativeResize(n+b.G.rows());a.G.bottomRows(b.G.rows())=b.G;a.h.tail(b.G.rows())=b.h;a.penalty.tail(b.G.rows())=b.penalty;}
TaskRows empty_tasks(int n){return {Matrix(0,n),Vector(0),Vector(0)};}
ConstraintRows empty_cons(int n){return {Matrix(0,n),Vector(0),Vector(0)};}
std::vector<int> lowest(const Vector&h,int n){std::vector<int> ids(h.size());std::iota(ids.begin(),ids.end(),0);if(n>=0&&n<h.size()){std::stable_sort(ids.begin(),ids.end(),[&](int a,int b){return h[a]<h[b];});ids.resize(n);}return ids;}
TaskRows pose_rows(const RobotKinematics&r,const RobotPose&p,const std::string&link,const Pose&offset,const Pose&target,double gain,double wp,double wr,bool offset_frame=false){
 auto tf=r.frame(p,link);auto J=r.jacobian(p,link);
 if(offset_frame){Pose shifted;for(int a=0;a<4;++a)for(int b=0;b<4;++b){double sum=0;for(int k=0;k<4;++k)sum=std::fma(tf(a,k),offset(k,b),sum);shifted(a,b)=sum;}
 Vec3 lever=shifted.topRightCorner<3,1>()-tf.topRightCorner<3,1>();
 for(int col=0;col<J.cols();++col)for(int k=0;k<3;++k){int a=(k+1)%3,b=(k+2)%3;J(k,col)+=std::fma(J(a+3,col),lever[b],-J(b+3,col)*lever[a]);}tf=shifted;}

 TrackedFrame t;t.position=tf.topRightCorner<3,1>();t.rotation=tf.topLeftCorner<3,3>();t.target=target.topRightCorner<3,1>();t.target_rotation=target.topLeftCorner<3,3>();t.Jv=J.topRows(3);t.Jw=J.bottomRows(3);t.gain_position=t.gain_rotation=gain;t.weight_position=wp;t.weight_rotation=wr;return frame_task({t});
}
Vector smooth_integrate(const Vector& q,const Vector& v){
 // Original RowProgram(robot.integrate(q,v,1)): x and z contract a*x
 // and a*z into rounded b*w and b*y, unlike standalone DiffIK.
 Vector out=q;out.head<3>()+=v.head<3>();out.tail(q.size()-7)+=v.tail(v.size()-6);
 const double sq=std::fma(v[5],v[5],std::fma(v[3],v[3],v[4]*v[4]));
 const bool small=sq<1e-8;const double theta=std::sqrt(small?1.:sq);
 const double w=small?std::fma(-.125,sq,1.):std::cos(theta*.5);
 const double scale=small?std::fma(-1./48.,sq,.5):std::sin(theta*.5)/theta;
 const double x=scale*v[3],y=scale*v[4],z=scale*v[5],a=q[3],b=q[4],c=q[5],d=q[6];
 out[3]=std::fma(-d,z,std::fma(-c,y,std::fma(a,w,-b*x)));
 out[4]=std::fma(-d,y,std::fma(c,z,std::fma(a,x,b*w)));
 out[5]=std::fma(x,d,std::fma(w,c,std::fma(a,y,-b*z)));
 out[6]=std::fma(d,w,std::fma(-c,x,std::fma(a,z,b*y)));
 out.segment<4>(3)/=std::sqrt(std::fma(out[6],out[6],std::fma(out[5],out[5],std::fma(out[3],out[3],out[4]*out[4]))));
 return out;
}
Vector difference(const Vector&a,const Vector&b){
 Vector d(a.size()-1);d.head<3>()=b.head<3>()-a.head<3>();
 // Original compiled robot.difference: conjugate-product and reductions
 // contract in the order frozen in difference-xla original object evidence.
 Eigen::Vector4d qr;
 qr[0]=std::fma(a[6],b[6],std::fma(a[5],b[5],std::fma(a[3],b[3],a[4]*b[4])));
 qr[1]=std::fma(b[5],a[6],std::fma(-a[5],b[6],std::fma(a[3],b[4],-b[3]*a[4])));
 qr[2]=std::fma(-b[4],a[6],std::fma(-b[3],a[5],std::fma(a[3],b[5],a[4]*b[6])));
 qr[3]=std::fma(-b[3],a[6],std::fma(b[4],a[5],std::fma(a[3],b[6],-a[4]*b[5])));
 qr/=std::sqrt(std::fma(qr[3],qr[3],std::fma(qr[2],qr[2],std::fma(qr[0],qr[0],qr[1]*qr[1]))));
 if(qr[0]<0)qr=-qr;
 double sq=std::fma(qr[3],qr[3],std::fma(qr[1],qr[1],qr[2]*qr[2])),w=qr[0];
 double scale=sq<1e-8?2/w*(1-sq/(3*w*w)):2*std::atan2(std::sqrt(sq),w)/std::sqrt(sq);
 d.segment<3>(3)=scale*qr.tail<3>();
 d.tail(a.size()-7)=b.tail(a.size()-7)-a.tail(a.size()-7);return d;
}
template<class Term> double reduceat_tail(size_t start,size_t count,const Term& term){
 if(count<8){double sum=-0.;for(size_t k=0;k<count;++k)sum+=term(start+k);return sum;}
 if(count<=128){double lane[8];for(size_t k=0;k<8;++k)lane[k]=term(start+k);size_t k=8;
  for(;k+8<=count;k+=8)for(size_t j=0;j<8;++j)lane[j]+=term(start+k+j);
  double sum=((lane[0]+lane[1])+(lane[2]+lane[3]))+((lane[4]+lane[5])+(lane[6]+lane[7]));
  for(;k<count;++k)sum+=term(start+k);return sum;
 }
 const size_t half=(count/2)/8*8;return reduceat_tail(start,half,term)+reduceat_tail(start+half,count-half,term);
}
int slot_size(int n){static const int sizes[]{1,2,3,4,5,6,7,8,10,12,14,16,20,24,28,32,40,48,56,64,80,96,112,128,160,192,224,256,320,384,448,512};for(int v:sizes)if(v>=n)return v;return n;}
// Column-major LAPACK lower-band matrix: ab(i-j,j)=H(i,j), i>=j.
struct Band {
 int T,n,u,N;Matrix ab;
 Band(int t,int m):T(t),n(m),u(2*m),N(t*m),ab(Matrix::Zero(2*m+1,t*m)){}
 void add(int i,int j,double v){if(i<j)std::swap(i,j);require(i>=0&&i<N&&j>=0&&i-j<=u,"body smoothing band index");ab(i-j,j)+=v;}
 void diagonal(int t,const Matrix&H){for(int i=0;i<n;++i)for(int j=0;j<=i;++j)add(t*n+i,t*n+j,H(i,j));}
 void next(int t,const Matrix&H){for(int i=0;i<n;++i)for(int j=0;j<n;++j)add((t+1)*n+j,t*n+i,H(i,j));}
 Vector solve(const Vector&g)const {require(g.size()==N&&g.allFinite()&&ab.allFinite(),"body smoothing nonfinite system");Matrix a=ab;Vector b=g;int info=0,one=1,lda=u+1;char lower='L';htmr_emr_scipy_dpbsv_(&lower,&N,&u,&one,a.data(),&lda,b.data(),&N,&info);if(info)throw std::runtime_error("body smoothing dpbsv info="+std::to_string(info));return b;}
};
}
NormalBlock body_normal(const Matrix&J,const Vector&w2,const Vector&r){
 require(J.rows()==w2.size()&&r.size()==J.rows(),"body normal row dimensions");
 Matrix A=J;for(int i=0;i<J.rows();++i)A.row(i)*=w2[i];NormalBlock out{Matrix::Zero(J.cols(),J.cols()),Vector::Zero(J.cols())};
#ifdef HTMR_HOI_BODY_NUMPY
 if(J.rows()&&J.cols()){
  scipy_cblas_dgemm64_(102,112,111,J.cols(),J.cols(),J.rows(),1,A.data(),A.rows(),J.data(),J.rows(),0,out.H.data(),out.H.rows());
  // NumPy matmul(WA, r[..., None]) dispatches a single-column result to
  // GEMV. WA is the column-major transpose of weighted C-order rows.
  Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> weighted=A;
  scipy_cblas_dgemv64_(102,111,J.cols(),J.rows(),1,weighted.data(),J.cols(),r.data(),1,0,out.g.data(),1);
 }
#else
 out.H=A.transpose()*J;out.g=A.transpose()*r;
#endif
 return out;
}
NormalBlock body_active_rows(const Matrix&J,std::span<const unsigned char>on,double w,const Vector&r){
 require(J.rows()==static_cast<int>(on.size())&&r.size()==J.rows(),"body active rows dimensions");NormalBlock out{Matrix::Zero(J.cols(),J.cols()),Vector::Zero(J.cols())};
 std::vector<int> rows;for(int p=0;p<J.rows();++p)if(on[p])rows.push_back(p);
 if(rows.empty())return out;
 // NumPy reduceat seeds each run with its first element, then adds the
 // strided add-reduction of the remaining elements (not a left fold).
 for(int i=0;i<J.cols();++i){auto gradient=[&](size_t k){int p=rows[k];return (J(p,i)*w)*r[p];};out.g[i]=gradient(0)+reduceat_tail(1,rows.size()-1,gradient);
 for(int j=0;j<J.cols();++j){auto product=[&](size_t k){int p=rows[k];return (J(p,i)*w)*J(p,j);};out.H(i,j)=product(0)+reduceat_tail(1,rows.size()-1,product);}}return out;
}
BodyStageOptions BodyStageOptions::from_config(const umr::Value&v){
 BodyStageOptions o;
#define READ(k) o.k=opt(v,#k,o.k)
 READ(steps_per_frame);READ(pass1_steps);READ(track_steps);READ(floor_sphere_rows);READ(sc_small_block);READ(joint_obj_rows);READ(contact_ramp);
 READ(palm_pos_weight);READ(palm_rot_weight);READ(palm_gain);READ(head_pin_pos_weight);READ(head_pin_rot_weight);
 READ(floor_rows_safe_m);READ(sc_select_m);READ(sc_narrow_m);READ(track_w_joint);READ(track_w_pelvis);READ(track_palm_scale);
 READ(joint_w_finger);READ(joint_w_finger_vel);READ(joint_w_pad);READ(track_w_finger);READ(joint_obj_allow_mm);READ(joint_obj_gain);READ(joint_obj_penalty);
 READ(joint_smooth_finger_acc);READ(joint_smooth_finger_prior);READ(smooth_iters);READ(smooth_active_rounds);READ(smooth_w_acc);READ(smooth_w_pelvis_acc);READ(smooth_w_rot_acc);
 READ(smooth_w_palm_mm);READ(smooth_w_palm_deg);READ(smooth_w_foot_mm);READ(smooth_w_swing_mm);READ(smooth_w_prior);READ(smooth_prior_waist);READ(smooth_prior_base_rot);
 READ(smooth_w_pelvis_mm);READ(smooth_w_vel);READ(smooth_w_trunk_deg);READ(smooth_w_arm_dir_cm);READ(smooth_w_floor_mm);READ(smooth_w_self_mm);READ(smooth_sc_bind_m);READ(smooth_sc_palm_scale);READ(smooth_damping);
 READ(smooth_w_knee_deg);READ(knee_sigma_frames);READ(smooth_w_head_mm);READ(smooth_w_head_vel);READ(smooth_head_still_mps);READ(smooth_head_moving_mps);READ(smooth_head_still_arm_acc);
#undef READ
 if(auto p=v.find("floor_sphere_rows");p&&p->kind==umr::Value::Kind::Null)o.floor_sphere_rows=-1;
 if(auto p=v.find("pass1_steps");p&&p->kind==umr::Value::Kind::Null)o.pass1_steps=o.steps_per_frame;
 if(auto p=v.find("sc_hand_hand_margin_m")){if(p->kind==umr::Value::Kind::Null)o.sc_hand_hand_margin_m.reset();else o.sc_hand_hand_margin_m=number(*p);}
 o.init_contact_lock=flag(v,"init_contact_lock",o.init_contact_lock);
 auto mode=word(v,"finger_mode","frozen");require(mode=="frozen"||mode=="track"||mode=="joint","invalid body finger_mode");o.finger_mode=mode=="joint"?BodyFingerMode::Joint:mode=="track"?BodyFingerMode::Track:BodyFingerMode::Frozen;
 auto cols=word(v,"joint_obj_columns","fingers"),sph=word(v,"joint_obj_spheres","fingers");require(cols=="fingers"||cols=="all","invalid joint_obj_columns");require(sph=="fingers"||sph=="hand","invalid joint_obj_spheres");o.joint_obj_finger_columns=cols=="fingers";o.joint_obj_fingers_only=sph=="fingers";
 auto pelvis=word(v,"smooth_pelvis_point","hip_centre");require(pelvis=="hip_centre"||pelvis=="pelvis_joint","invalid smooth_pelvis_point");o.smooth_hip_centre=pelvis=="hip_centre";
 o.elbow={opt(v,"smooth_w_elbow_cm",5),opt(v,"smooth_elbow_free_scale",.3),opt(v,"smooth_elbow_bind_scale",0),int(opt(v,"smooth_elbow_start_iter",0)),int(opt(v,"smooth_elbow_hold_iters",2)),int(opt(v,"smooth_elbow_extra_iters",2))};return o;
}
struct BodyStage::Impl {
 RobotKinematics robot;EngineSettings settings;BodyStageBindings bind;BodyStageOptions cfg;
 umr::Value normalized,robot_config;bool raw=false,full_floor=false;
 // Explicit compiler entry point, independent of trajectory values or shape.
 // Original production ScanProgram receives dt as data; direct jitted scans
 // may close over a constant dt and reassociate scale*(v*dt).
 enum class ScanContext { RuntimeDt, ConstantDt };
 ScanContext scan_context=ScanContext::RuntimeDt;
 std::vector<int> active,active_joint,finger_q,finger_v,hand_spheres;
 std::vector<unsigned char> controllable,last_mask;Vector last_hmin;int last_broad_pairs=0;
 std::map<int,std::pair<Vec3,double>> bounds;
 Impl(RobotKinematics r,EngineSettings s,BodyStageBindings b,BodyStageOptions o):robot(std::move(r)),settings(std::move(s)),bind(std::move(b)),cfg(o){
  require(cfg.steps_per_frame>0&&cfg.pass1_steps>0&&cfg.track_steps>0&&cfg.smooth_active_rounds>0,"body stage iteration counts");
  require(cfg.floor_sphere_rows==-1||cfg.floor_sphere_rows>0,"body floor cap");require(cfg.sc_small_block>0&&cfg.joint_obj_rows>0,"body collision row counts");
  std::sort(bind.finger_joints.begin(),bind.finger_joints.end());std::set<int> fingers,fix;
  for(int j:bind.finger_joints){require(j>=0&&j<robot.nv()-6&&fingers.insert(j).second,"body finger joint index");finger_q.push_back(j+7);finger_v.push_back(j+6);}
  for(int j:bind.fixed_joints){require(j>=0&&j<robot.nv()-6&&fix.insert(j).second&&!fingers.contains(j),"body fixed joint index");}
  for(int j=0;j<robot.nv();++j){if(j<6||!fix.contains(j-6)){active_joint.push_back(j);if(j<6||!fingers.contains(j-6))active.push_back(j);}}
  if(bind.default_q.size()==0){bind.default_q=Vector::Zero(robot.nq());bind.default_q[3]=1;}
  require(bind.default_q.size()==robot.nq()&&bind.default_q.allFinite()&&bind.default_q.segment<4>(3).norm()>0,"body default q");
  auto p=robot.forward(bind.default_q);for(const auto&link:bind.wrist_links)require(p.links.contains(link),"body wrist link");require(p.links.contains(bind.torso_link),"body torso link");
  settings.profile=EngineProfile::Standalone;settings.capsule_normal_context=CapsuleNormalContext::Standalone;settings.violation_cost_context=ViolationCostContext::Standalone;
  // Velocity limit division belongs to the original locomotion solver steps.

  if(settings.regularization.size()==0)settings.regularization=Vector::Constant(robot.nv(),1e-6);
  require(settings.regularization.size()==robot.nv(),"body regularization dimensions");
  if(settings.lower.size()==0)settings.lower=robot.lower_limits();if(settings.upper.size()==0)settings.upper=robot.upper_limits();if(settings.velocity.size()==0)settings.velocity=robot.velocity_limits();
  require(settings.lower.size()==robot.nv()-6&&settings.upper.size()==settings.lower.size()&&settings.velocity.size()==settings.lower.size(),"body limits dimensions");
  auto&g=settings.sphere_collision;
  std::vector<int> side(g.spheres.size(),-1);std::map<int,int> frame_side;
  for(int i=0;i<static_cast<int>(g.spheres.size());++i){auto&s=g.spheres[i];for(int k=0;k<2;++k)if(s.link==bind.wrist_links[k]||std::find(bind.hand_links[k].begin(),bind.hand_links[k].end(),s.link)!=bind.hand_links[k].end()){side[i]=k;frame_side[s.frame]=k;hand_spheres.push_back(i);}}
  std::stable_sort(hand_spheres.begin(),hand_spheres.end(),[&](int a,int b){return side[a]<side[b];});
  if(cfg.sc_hand_hand_margin_m)for(auto&pair:g.pairs)if(side[pair.a]>=0&&side[pair.b]>=0&&side[pair.a]!=side[pair.b])pair.margin=*cfg.sc_hand_hand_margin_m;
  if(!g.pairs.empty())prepare_sphere_collision_blocks(g);
  controllable.assign(g.blocks.size(),1);for(size_t i=0;i<g.blocks.size();++i){auto&bl=g.blocks[i];if(frame_side.contains(bl.a)&&frame_side.contains(bl.b)&&frame_side[bl.a]==frame_side[bl.b])controllable[i]=0;}
  for(const auto&s:g.spheres)bounds.try_emplace(s.frame,Vec3::Zero(),-1);
  for(auto&[frame,br]:bounds){int count=0;for(const auto&s:g.spheres)if(s.frame==frame){br.first+=s.center;++count;}br.first/=count;for(const auto&s:g.spheres)if(s.frame==frame)br.second=std::max(br.second,(s.center-br.first).norm()+s.radius);}
  full_floor=cfg.floor_sphere_rows<0||floor_cap()>=std::min(int(settings.floor_spheres.size()),settings.sphere_rows<0?int(settings.floor_spheres.size()):settings.sphere_rows);
 }
 int floor_cap()const {int k=settings.sphere_rows;if(cfg.floor_sphere_rows>=0)k=k<0?cfg.floor_sphere_rows:std::min(k,cfg.floor_sphere_rows);return k<0?int(settings.floor_spheres.size()):k;}
 double gain()const{return cfg.palm_gain<0?settings.gain:cfg.palm_gain;}
 double max_gain(bool self,bool free)const{double g=std::max({gain(),settings.gain,settings.limit_gain});if(!settings.floor_spheres.empty()||!settings.floor_points.empty()||!settings.body_points.empty())g=std::max(g,settings.floor_gain);if(self)g=std::max(g,settings.collision_gain);if(!settings.feet.empty()&&settings.no_slip.plant_weight>0)g=std::max(g,settings.no_slip.plant_gain);if(free)g=std::max(g,cfg.joint_obj_gain<0?settings.collision_gain:cfg.joint_obj_gain);return g;}
 void validate(std::span<const BodyStageFrame>fr,double fps)const {
  require(!fr.empty()&&fps>0&&std::isfinite(fps),"body frames/fps");
  for(const auto&f:fr){require(f.body.targets.size()==settings.tracks.size(),"body tracked frame count");require(f.fingers.size()==static_cast<int>(finger_q.size())&&f.fingers.allFinite(),"body fingers shape/nonfinite");for(const auto&p:f.palms)require(p.allFinite(),"body palm target nonfinite");require(f.palm_weights.allFinite()&&f.head.allFinite()&&std::isfinite(f.head_weight),"body task weights/head");for(const auto&p:f.object_planes)require(p.rows()>0&&p.cols()==4&&p.allFinite(),"body object planes");}
 }
 ConstraintRows self_rows(const Vector&q,const RobotPose&p,bool smooth_raw=false)const;
 BodyStageRows rows(const Vector&,const BodyStageFrame&,bool,bool,const Vector&,const Vector*track=nullptr,const Eigen::Vector4d* fk_quaternion=nullptr)const;
 std::vector<unsigned char> select(const Matrix&);
 double gap(const Matrix&)const;
 BodyStageResult pass(std::span<const BodyStageFrame>,double,const Vector*,bool,bool,int,const Matrix*track=nullptr);
};
ConstraintRows BodyStage::Impl::self_rows(const Vector&,const RobotPose&p,bool smooth_raw)const {
 const auto&full=settings.sphere_collision;if(last_mask.empty()||std::none_of(last_mask.begin(),last_mask.end(),[](auto x){return x;}))return empty_cons(robot.nv());
 SphereCollisionGeometry g=full;g.blocks.clear();int small=0,big=0;std::map<int,int> count;for(const auto&s:g.spheres)++count[s.frame];
 for(size_t i=0;i<last_mask.size();++i)if(last_mask[i]){auto&b=full.blocks[i];g.blocks.push_back(b);if(count[b.a]<=cfg.sc_small_block&&count[b.b]<=cfg.sc_small_block)++small;else ++big;}
 int slots=(small?slot_size(small):0)+(big?slot_size(big):0),desired=settings.collision_rows<0?slots:std::min(slots,settings.collision_rows);
 auto rows=sphere_collision_rows(robot,p,g,true,std::min(desired,int(g.blocks.size())),smooth_raw?1.:settings.collision_gain,settings.collision_penalty).rows;
 if(rows.G.rows()<desired){int pad=desired-rows.G.rows();append(rows,{Matrix::Zero(pad,robot.nv()),Vector::Constant(pad,(smooth_raw?1.:settings.collision_gain)*1e3),Vector::Constant(pad,settings.collision_penalty)});}return rows;
}
BodyStageRows BodyStage::Impl::rows(const Vector&q,const BodyStageFrame&f,bool self,bool free,const Vector&previous,const Vector*tracking,const Eigen::Vector4d* fk_quaternion)const {
 require(q.size()==robot.nq()&&q.allFinite(),"body q shape/nonfinite");auto p=fk_quaternion?robot.forward_with_root_quaternion(q,*fk_quaternion):robot.forward(q);auto tasks=empty_tasks(robot.nv());const auto&act=free?active_joint:active;
 auto joint_task=[&](std::span<const int> vv,const Vector&target,double w,double g){require(target.size()==static_cast<int>(vv.size()),"body joint task target");TaskRows t{Matrix::Zero(vv.size(),robot.nv()),Vector(vv.size()),Vector::Constant(vv.size(),w)};for(size_t i=0;i<vv.size();++i){t.J(i,vv[i])=1;t.desired[i]=-g*(q[vv[i]+1]-target[i]);}append(tasks,t);};
 if(tracking){std::vector<int>j(active.begin()+6,active.end());Vector target(j.size());for(size_t i=0;i<j.size();++i)target[i]=(*tracking)[j[i]+1];joint_task(j,target,cfg.track_w_joint,settings.gain);auto tp=robot.forward(*tracking);append(tasks,pose_rows(robot,p,robot.root_link(),Pose::Identity(),robot.frame(tp,robot.root_link()),settings.gain,cfg.track_w_pelvis,cfg.track_w_pelvis));}
 else {
  for(size_t i=0;i<settings.tracks.size();++i){Pose target=Pose::Identity();target.topRightCorner<3,1>()=f.body.targets.at(i).position;target.topLeftCorner<3,3>()=f.body.targets[i].rotation;auto&t=settings.tracks[i];append(tasks,pose_rows(robot,p,t.link,Pose::Identity(),target,settings.gain,t.position_weight,t.rotation_weight));}
  if(!settings.feet.empty()){std::vector<FootPoint> feet;for(auto&pt:settings.feet)feet.push_back({robot.point_position(p,pt.link,pt.point).z(),pt.foot,robot.jacobian(p,pt.link,pt.point).topRows(3)});Vector contact=f.body.contact;if(contact.size()==0)contact=Vector::Zero(2);append(tasks,no_slip(feet,contact,settings.no_slip));}
 }
 Pose head=Pose::Identity();head.topRightCorner<3,1>()=bind.head_centre;append(tasks,pose_rows(robot,p,bind.torso_link,head,f.head,gain(),cfg.head_pin_pos_weight*f.head_weight,cfg.head_pin_rot_weight*f.head_weight,true));
 for(int k=0;k<2;++k){double w=f.palm_weights[k]*(tracking?cfg.track_palm_scale:1);append(tasks,pose_rows(robot,p,bind.wrist_links[k],bind.palm_mounts[k],f.palms[k],gain(),cfg.palm_pos_weight*w,cfg.palm_rot_weight*w,true));}
 if(free){joint_task(finger_v,tracking?f.fingers_track:f.fingers,tracking?cfg.track_w_finger:cfg.joint_w_finger,gain());joint_task(finger_v,previous.size()?previous:f.fingers,cfg.joint_w_finger_vel,gain());
  for(const auto&pad:f.pads){Matrix J=robot.jacobian(p,pad.link,pad.local).topRows(3);Vector e=robot.point_position(p,pad.link,pad.local)-pad.target;append(tasks,{J,-gain()*e,Vector::Constant(3,cfg.joint_w_pad*pad.weight)});}
 }
 auto c=empty_cons(robot.nv());
 if(robot.nv()>6){Vector vmax=settings.velocity/double(settings.trajectory.steps);auto all=joint_limits(q.tail(q.size()-7),settings.lower,settings.upper,-vmax,vmax,6,settings.limit_gain);std::vector<int>keep;for(int i=0;i<all.G.rows();++i){bool on=false;for(int j:act)on|=all.G(i,j)!=0;if(on)keep.push_back(i);}ConstraintRows lim{Matrix(keep.size(),robot.nv()),Vector(keep.size()),Vector(keep.size())};for(size_t i=0;i<keep.size();++i){lim.G.row(i)=all.G.row(keep[i]);lim.h[i]=all.h[keep[i]];lim.penalty[i]=all.penalty[keep[i]];}append(c,lim);}
 if(!settings.floor_spheres.empty())append(c,sphere_floor(robot,p,settings.floor_spheres,full_floor?settings.sphere_rows:floor_cap(),settings.floor_gain,settings.floor_penalty,settings.floor_margin));
 if(!settings.floor_points.empty()){std::vector<FloorSphere>points;for(auto&link:settings.floor_points)for(auto&pt:link.points)points.push_back({link.link,pt,0});append(c,sphere_floor(robot,p,points,settings.point_rows,settings.floor_gain,settings.floor_penalty,settings.floor_margin));}
 if(!settings.body_points.empty())append(c,link_point_floor(robot,p,settings.body_points,settings.body_rows,settings.floor_gain,settings.floor_penalty,settings.floor_margin).rows);
 if(free){require(!f.object_planes.empty()||hand_spheres.empty(),"free-finger body pass requires object planes");std::vector<int>sphere;for(int i:hand_spheres){auto&s=settings.sphere_collision.spheres[i];if(!cfg.joint_obj_fingers_only||(s.link!=bind.wrist_links[0]&&s.link!=bind.wrist_links[1]))sphere.push_back(i);}
  Vector h(sphere.size());std::vector<Vec3>normal(sphere.size());for(size_t k=0;k<sphere.size();++k){auto&s=settings.sphere_collision.spheres[sphere[k]];Vec3 x=robot.point_position(p,s.link,s.center);double sd=std::numeric_limits<double>::infinity();for(auto&part:f.object_planes){double hi=-std::numeric_limits<double>::infinity();int best=0;for(int j=0;j<part.rows();++j){double v=part.row(j).head<3>().dot(x)+part(j,3);if(v>hi){hi=v;best=j;}}if(hi<sd){sd=hi;normal[k]=part.row(best).head<3>();}}h[k]=sd-s.radius+.001*cfg.joint_obj_allow_mm;}
  auto keep=lowest(h,cfg.joint_obj_rows);double g=cfg.joint_obj_gain<0?settings.collision_gain:cfg.joint_obj_gain,pen=cfg.joint_obj_penalty<0?settings.collision_penalty:cfg.joint_obj_penalty;ConstraintRows barrier{Matrix::Zero(keep.size(),robot.nv()),Vector(keep.size()),Vector::Constant(keep.size(),pen)};for(size_t i=0;i<keep.size();++i){int k=keep[i];auto&s=settings.sphere_collision.spheres[sphere[k]];Eigen::RowVectorXd row=-(normal[k].transpose()*robot.jacobian(p,s.link,s.center).topRows(3)).eval();if(cfg.joint_obj_finger_columns){for(int j:finger_v)barrier.G(i,j)=row[j];}else barrier.G.row(i)=row;barrier.h[i]=g*h[k];}append(c,barrier);
 }
 if(self)append(c,self_rows(q,p));
 // Original ReducedDiffIK forms the complete Gram before selecting columns.
 auto full=assemble(tasks,settings.regularization,0,c.G,c.h,c.penalty,Matrix(0,robot.nv()),Vector(0));Qp reduced=full.qp;reduced.P=cols(cols(full.qp.P,act).transpose(),act).transpose();reduced.c=entries(full.qp.c,act);reduced.G=cols(full.qp.G,act);reduced.A=cols(full.qp.A,act);
 return {std::move(tasks),std::move(c),{std::move(reduced),full.cost},act};
}
namespace {
const umr::Value& need(const umr::Value&v,const std::string&k){auto p=v.find(k);if(!p)throw std::invalid_argument("HOI body missing "+k);return *p;}
RobotKinematics combined_kinematics(const CombinedHoiRobot&c){
 std::vector<std::string> names;for(auto&[name,child]:need(c.humanoid,"joint_to_child").entries)names.push_back(name);
 // RobotKinematics owns the parser. The transient input is removed on every exit.
 std::string path=(std::filesystem::temp_directory_path()/"htmr-hoi-body-XXXXXX").string();
 int fd=mkstemp(path.data());if(fd<0)throw std::runtime_error("cannot create HOI URDF parser input");
 struct File{int fd;std::string path;~File(){close(fd);unlink(path.c_str());}} file{fd,path};
 size_t done=0;while(done<c.urdf.size()){auto n=write(fd,c.urdf.data()+done,c.urdf.size()-done);if(n<=0)throw std::runtime_error("cannot write HOI URDF parser input");done+=n;}
 return RobotKinematics::from_urdf(path,names);
}
BodyStageBindings bindings_for(const RobotKinematics&r,const CombinedHoiRobot&c,const umr::Value&n,const Vec3&head,std::span<const std::string>fixed){
 BodyStageBindings b;b.wrist_links=c.mount_parents;b.palm_mounts=c.mounts;b.head_centre=head;
 auto id=[&](const std::string&name){auto it=std::find(r.joint_order().begin(),r.joint_order().end(),name);require(it!=r.joint_order().end(),"HOI body joint absent");return int(it-r.joint_order().begin());};
 for(int side=0;side<2;++side){for(auto&name:c.hand_joints[side])b.finger_joints.push_back(id(name));std::set<std::string> descendants{b.wrist_links[side]};bool change=true;while(change){change=false;for(auto&j:r.joints())if(descendants.contains(j.parent))change|=descendants.insert(j.child).second;}for(auto&link:descendants)if(link!=b.wrist_links[side])b.hand_links[side].push_back(link);}
 for(auto&name:fixed)b.fixed_joints.push_back(id(name));
 int torso_count=0;const auto&fs=need(n,"frames").items;for(size_t i=0;i<fs.size();++i){if(need(fs[i],"human").text=="spine3"){b.torso_link=need(fs[i],"robot").text;++torso_count;}if(need(fs[i],"position").text=="root")b.root_target=i;}require(torso_count==1,"HOI body needs one spine3 frame");
 for(int k=0;k<2;++k){auto side=k==0?"left":"right";auto key=std::string(side)+"_foot";auto parent=need(need(need(c.humanoid,"end_effectors"),key),"parent_joint").text;b.foot_links[k]=need(need(c.humanoid,"joint_to_child"),parent).text;b.arm_links[k]={std::string(side)+"_shoulder_roll_link",std::string(side)+"_elbow_link",std::string(side)+"_wrist_roll_link"};}
 for(auto&link:need(need(n,"scaling"),"robot_hip_center").items)b.hip_links.push_back(link.text);
 b.default_q=Vector::Zero(r.nq());b.default_q[3]=1;b.default_q[2]=number(need(c.humanoid,"default_base_height"));return b;
}
}
umr::Value load_hoi_body_config(const std::filesystem::path&root,const CombinedHoiRobot&c,const umr::Value&cfg){
 using V=umr::Value;auto name=word(cfg,"body_config","smplx_to_"+c.body_name);std::filesystem::path p=name;if(p.extension().empty())p=std::filesystem::path("locomotion")/(name+".json");auto n=load_locomotion_config(p,root);
 const auto base=need(n,"robot").text;require(base==c.body_name,"HOI body_config robot differs from composed body");
 auto floor=need(n,"floor");floor.set("body_points",V{});n.set("floor",floor);
 auto limits=need(n,"joint_limit_overrides");std::erase_if(limits.entries,[](auto&v){return v.first=="head_pitch_joint"||v.first=="head_yaw_joint";});n.set("joint_limit_overrides",limits);
 V sc=umr::parse_json(R"({"max_rows":64,"gain":30,"margin":0.006,"selection":"links","extra_pairs":[],"zero_pose_clearance":false,"penalty":null,"pairs_per_link":4,"multi_links":4,"capsules":null})");
 require(base=="unitree_g1"||base=="unitree_h2","unsupported original HOI body collision profile");if(base=="unitree_g1"){sc.set("margin",V::floating(.002));sc.set("zero_pose_clearance",V::logical(true));sc.set("penalty",V::floating(1e8));sc.set("extra_pairs",umr::parse_json(R"([["torso_link","left_shoulder_yaw_link"],["torso_link","right_shoulder_yaw_link"]])"));}n.set("self_collision",sc);
 auto cl=need(n,"contact_lock");for(auto&[key,val]:umr::parse_json(R"({"target_lock_frames":0,"no_slip_weight":600.0,"ramp_in_frames":0,"blend_frames":2})").entries)cl.set(key,val);
 for(auto key:{"plant_weight","no_slip_weight"})if(auto v=cfg.find(key);v&&v->kind!=V::Kind::Null)cl.set(key,*v);n.set("contact_lock",cl);
 auto solver=need(n,"solver");solver.set("root_smooth_weight",V::floating(0));solver.set("sca_smooth_weight",V::floating(0));n.set("solver",solver);
 auto fs=need(n,"frames");std::string torso;for(auto&f:fs.items)if(need(f,"human").text=="spine3"){require(torso.empty(),"duplicate HOI torso tracking frame");torso=need(f,"robot").text;}require(!torso.empty(),"missing HOI torso tracking frame");
 for(auto&f:fs.items){auto link=need(f,"robot").text;if(link.ends_with("_elbow_link")&&opt(cfg,"elbow_pos_weight",0)>0)f.set("pos_weight",V::floating(opt(cfg,"elbow_pos_weight",0)));for(auto[key,target]:{std::pair{"pelvis_pos_weight","pelvis"},std::pair{"torso_rot_weight",torso.c_str()}})if(link==target)if(auto v=cfg.find(key);v&&v->kind!=V::Kind::Null)f.set(std::string(key)=="torso_rot_weight"?"rot_weight":"pos_weight",*v);}
 n.set("frames",fs);for(auto key:{"sigma_rot","sigma_pos"})if(auto v=cfg.find(key);v&&v->kind!=V::Kind::Null)n.set(key,*v);
 // Original LocomotionRetargeter receives the combined model separately from
 // lcfg.robot (which continues to name the body profile).
 return n;
}
BodyStage::BodyStage(RobotKinematics r,EngineSettings s,BodyStageBindings b,BodyStageOptions o):impl_(std::make_unique<Impl>(std::move(r),std::move(s),std::move(b),o)){}
BodyStage::BodyStage(RunnerOptions o,const CombinedHoiRobot&c,const umr::Value&cfg,const Vec3&head,std::span<const std::string>fixed){
 if(o.config_root.empty())o.config_root=(o.repository_root.empty()?std::filesystem::current_path():o.repository_root)/"configs/emr";
 auto n=load_hoi_body_config(o.config_root,c,cfg);auto r=combined_kinematics(c);auto rc=c.humanoid;if(o.spheres)rc.set("default_spheres",umr::Value::string(*o.spheres));
 auto geo=resolve_geometry_assets(r,n,rc,o.config_root);auto settings=configure_engine(r,n,rc,30.,geo,o.floor,true);auto b=bindings_for(r,c,n,head,fixed);
 impl_=std::make_unique<Impl>(std::move(r),std::move(settings),std::move(b),BodyStageOptions::from_config(cfg));impl_->normalized=std::move(n);impl_->robot_config=std::move(rc);impl_->raw=true;
 auto context=word(cfg,"native_scan_compilation_context","runtime_dt");
 require(context=="runtime_dt"||context=="constant_dt","unknown HOI scan compilation context");
 impl_->scan_context=context=="constant_dt"?Impl::ScanContext::ConstantDt:Impl::ScanContext::RuntimeDt;
}
BodyStage::BodyStage(const LocomotionRunner&r,const CombinedHoiRobot&c,const umr::Value&cfg,const Vec3&h,std::span<const std::string>fixed):BodyStage(r.options(),c,cfg,h,fixed){}
BodyStage::~BodyStage()=default;BodyStage::BodyStage(BodyStage&&)noexcept=default;BodyStage&BodyStage::operator=(BodyStage&&)noexcept=default;
const std::vector<int>&BodyStage::active_columns()const{return impl_->active;}
const BodyStageBindings&BodyStage::bindings()const{return impl_->bind;}
const RobotKinematics&BodyStage::robot()const{return impl_->robot;}
const EngineSettings&BodyStage::settings()const{return impl_->settings;}
const umr::Value&BodyStage::normalized_config()const{return impl_->normalized;}
BodyStageRows BodyStage::linearize(const Vector&q,const BodyStageFrame&f,bool self,bool free,const Vector&prev)const{
 auto out=impl_->rows(q,f,self,free,prev);
#ifdef HTMR_HOI_BODY_NUMPY
 // The eager original _qp inspection materializes weighted rows before its
 // GEMV. Whole compiled solver rows retain their own reduction context.
 for(size_t j=0;j<out.active.size();++j){double sum=0;for(int k=0;k<out.tasks.J.rows();++k){double a=-out.tasks.weight[k]*out.tasks.desired[k],b=out.tasks.weight[k]*out.tasks.J(k,out.active[j]);sum=std::fma(a,b,sum);}out.reduced.qp.c[j]=sum;}
#endif
 return out;
}
std::vector<BodyStageFrame>BodyStage::frames(const BodyStageRawInput&in)const{
 auto&i=*impl_;require(i.raw,"raw frames require configured BodyStage");in.body.validate();require(in.targets.size()==in.body.num_frames(),"HOI raw target frame count");auto opt=configure_human_frames(in.body,i.robot,i.normalized,i.robot_config,i.settings);opt.clip=in.params;opt.prepared.scale=in.params.scale;auto body=frames_from_human(in.body,opt);
 // HOI's original init/ScanProgram materializes leg*hips before the root
 // offset dot/add fusion. Locomotion's RetargetCompiled root FMA is a
 // different compilation context. Reuse identical smoothing/contact/pose
 // preprocessing with a zero offset/drop to obtain that rounded product.
 auto centre_options=opt;centre_options.prepared.root_offset.setZero();
 centre_options.prepared.scale.drop=0.;
 auto centres=frames_from_human(in.body,centre_options);
 for(size_t t=0;t<body.size();++t)for(size_t k=0;k<opt.prepared.targets.size();++k)
  if(opt.prepared.targets[k].mode==PositionMode::Root){
   const Vec3 offset=body[t].targets[k].rotation*opt.prepared.root_offset;
   body[t].targets[k].position=centres[t].targets[k].position+offset;
   body[t].targets[k].position.z()-=opt.prepared.scale.drop;
  }
 auto out=in.targets;for(size_t t=0;t<out.size();++t){out[t].body=std::move(body[t]);if(i.cfg.smooth_w_trunk_deg>0&&!out[t].trunk_rotations){int torso=-1;for(size_t k=0;k<i.settings.tracks.size();++k)if(i.settings.tracks[k].link==i.bind.torso_link)torso=k;require(torso>=0,"HOI torso target absent");out[t].trunk_rotations=std::array<Mat3,2>{out[t].body.targets[i.bind.root_target].rotation,out[t].body.targets[torso].rotation};}}return out;
}
std::vector<std::array<Mat3,2>> BodyStage::trunk_rotations(const Matrix& q) const {
 const auto& i=*impl_;
 require(q.cols()==i.robot.nq()&&q.allFinite(),"trunk trajectory dimensions/nonfinite");
 std::vector<std::array<Mat3,2>> out(q.rows());
 for(Eigen::Index t=0;t<q.rows();++t){
  const auto pose=i.robot.forward(q.row(t).transpose());
  out[t][0]=i.robot.frame(pose,i.robot.root_link()).topLeftCorner<3,3>();
  out[t][1]=i.robot.frame(pose,i.bind.torso_link).topLeftCorner<3,3>();
 }
 return out;
}
Matrix BodyStage::foot_weights(const HumanMotion&m)const{
 auto&i=*impl_;require(i.raw,"raw foot weights require configured BodyStage");m.validate();const auto&cl=need(i.normalized,"contact_lock");const auto T=m.num_frames(),J=m.joint_names.size();FootTrack ankles(T),toes(T);for(size_t t=0;t<T;++t){for(auto&name:need(cl,"ankles").items)ankles[t].push_back(m.positions[t*J+m.index(name.text)]);for(auto&name:need(cl,"toes").items)toes[t].push_back(m.positions[t*J+m.index(name.text)]);}auto detected=foot_contacts(ankles,toes,m.fps,number(need(cl,"floor_percentile")),number(need(cl,"height_margin")),number(need(cl,"speed_thresh")));auto weights=contact_weights(detected,int(number(need(cl,"min_frames"))),int(number(need(cl,"blend_frames"))));Matrix out(T,need(cl,"ankles").items.size());for(int t=0;t<out.rows();++t)for(int k=0;k<out.cols();++k)out(t,k)=weights[t][k];return out;
}
std::vector<std::array<Pose,2>>BodyStage::palm_poses(const Matrix&q)const{
 auto&i=*impl_;require(q.cols()==i.robot.nq()&&q.allFinite(),"palm trajectory dimensions");
 std::vector<std::array<Pose,2>>out(q.rows());
 for(int t=0;t<q.rows();++t){
#if defined(__linux__) && defined(__x86_64__)
  // Original palm RowProgram materializes the local joint transform without
  // FMA contraction, then uses fused world-chain products. Solver FK keeps
  // its existing compilation context. forward_sanity supplies this arithmetic;
  // the validation above still rejects nonfinite trajectory inputs.
  auto p=i.robot.forward_sanity(q.row(t).transpose());
#else
  auto p=i.robot.forward(q.row(t).transpose());
#endif
  for(int k=0;k<2;++k)out[t][k]=i.robot.frame(p,i.bind.wrist_links[k],i.bind.palm_mounts[k]);
 }
 return out;
}
double BodyStage::Impl::gap(const Matrix&q)const{
 require(q.cols()==robot.nq()&&q.allFinite(),"floor trajectory dimensions");if(full_floor||floor_cap()>=int(settings.floor_spheres.size()))return std::numeric_limits<double>::infinity();double result=std::numeric_limits<double>::infinity();for(int t=0;t<q.rows();++t){auto p=robot.forward(q.row(t).transpose());Vector h(settings.floor_spheres.size());for(int k=0;k<h.size();++k){auto&s=settings.floor_spheres[k];h[k]=robot.point_position(p,s.link,s.center).z()-s.radius-settings.floor_margin;}auto ids=lowest(h,floor_cap()+1);result=std::min(result,h[ids.back()]);}return result;
}
double BodyStage::floor_gap(const Matrix&q)const{return impl_->gap(q);}
std::vector<unsigned char>BodyStage::Impl::select(const Matrix&q){
 require(q.cols()==robot.nq()&&q.rows()>0&&q.allFinite(),"pair selection trajectory");auto&g=settings.sphere_collision;std::vector<unsigned char>mask(g.blocks.size(),0);last_hmin=Vector::Constant(g.blocks.size(),std::numeric_limits<double>::infinity());last_broad_pairs=0;
 std::map<int,std::string>links;for(auto&s:g.spheres)links[s.frame]=s.link;std::vector<RobotPose>poses;poses.reserve(q.rows());for(int t=0;t<q.rows();++t)poses.push_back(robot.forward(q.row(t).transpose()));
 for(size_t k=0;k<g.blocks.size();++k){if(!controllable[k])continue;auto&block=g.blocks[k];bool broad=false;for(auto&p:poses){auto ba=bounds.at(block.a),bb=bounds.at(block.b);Vec3 a=robot.point_position(p,links.at(block.a),ba.first)-p.root_position,b=robot.point_position(p,links.at(block.b),bb.first)-p.root_position;double d=std::sqrt(std::max(0.,a.squaredNorm()+b.squaredNorm()-2*a.dot(b)))-ba.second-bb.second;if(d<cfg.sc_select_m){broad=true;break;}}if(!broad)continue;++last_broad_pairs;
  for(size_t t=0;t<poses.size();t+=2){auto&p=poses[t];for(int pi:block.pair_index){if(pi<0)continue;auto&pair=g.pairs.at(pi);auto&a=g.spheres[pair.a];auto&b=g.spheres[pair.b];Vec3 x=robot.point_position(p,a.link,a.center)-robot.frame(p,a.link).topRightCorner<3,1>(),y=robot.point_position(p,b.link,b.center)-robot.frame(p,a.link).topRightCorner<3,1>();double h=std::sqrt(std::max(0.,x.squaredNorm()+y.squaredNorm()-2*x.dot(y)))-a.radius-b.radius-pair.tolerance-pair.margin;last_hmin[k]=std::min(last_hmin[k],h);}}
  mask[k]=last_hmin[k]<cfg.sc_narrow_m;
 }return mask;
}
std::vector<unsigned char>BodyStage::select_pairs(const Matrix&q){return impl_->select(q);}
BodyStageResult BodyStage::Impl::pass(std::span<const BodyStageFrame>fr,double fps,const Vector*start,bool self,bool locked,int steps,const Matrix*tracking){
 const auto pass_start=BodyClock::now();
 validate(fr,fps);bool free=tracking?cfg.finger_mode!=BodyFingerMode::Frozen:cfg.finger_mode==BodyFingerMode::Joint;
 if(tracking){require(tracking->rows()==int(fr.size())&&tracking->cols()==robot.nq()&&tracking->allFinite(),"body tracking trajectory dimensions");if(free)for(auto&f:fr)require(f.fingers_track.size()==int(finger_q.size()),"body tracking finger prior missing");}
 Vector q=start?*start:bind.default_q;if(!start){require(bind.root_target>=0&&bind.root_target<int(fr[0].body.targets.size()),"body root target");auto&root=fr[0].body.targets[bind.root_target];q.head<3>()=root.position;q.segment<4>(3)=frax_matrix_quaternion(root.rotation);}if(!tracking)for(size_t k=0;k<finger_q.size();++k)q[finger_q[k]]=fr[0].fingers[k];
 auto&act=free?active_joint:active;Integrate integ=[&](const Vector&q,const Vector&v,double dt){Vector full=Vector::Zero(robot.nv());for(size_t j=0;j<act.size();++j)full[act[j]]=v[j];return scan_context==ScanContext::ConstantDt?integrate_quaternion_base_scan_context(q,full,dt).q:integrate_quaternion_base(q,full,dt);};
 std::optional<Eigen::Vector4d> candidate_fk;
 // In the original convergence body integrate and the next solve share one
 // compiled expression: FK consumes raw/(integration_norm*FK_norm).
 Integrate converge_integ=[&](const Vector&q,const Vector&v,double dt){Vector full=Vector::Zero(robot.nv());for(size_t j=0;j<act.size();++j)full[act[j]]=v[j];auto integrated=integrate_quaternion_base_context(q,full,dt);candidate_fk=integrated.fk_quaternion;return integrated.q;};
 auto first=fr[0];Vector prev=tracking?entries(q,finger_q):first.fingers;Vector trackq=tracking?tracking->row(0).transpose().eval():Vector();auto linear=[&](const Vector&q){auto out=rows(q,first,self,free,prev,tracking?&trackq:nullptr,candidate_fk?&*candidate_fk:nullptr).reduced;candidate_fk.reset();return out;};auto qp=linear(q).qp;State state{q,{Vector::Zero(act.size()),Vector::Zero(qp.A.rows()),Vector::Zero(qp.G.rows())}};
 BodyStageResult result;result.q.resize(fr.size(),robot.nq());int maxit=tracking?100:settings.trajectory.converge_max_iters;double tol=tracking?1e-4:settings.trajectory.converge_tol;
 if(!locked&&!cfg.init_contact_lock&&!tracking)first.body.contact.setZero();auto init=converge(state,linear,converge_integ,maxit,1/max_gain(self,free),tol,settings.trajectory.qp);state=std::move(init.state);result.info.initialization_iterations=init.iterations;
 if(!locked&&!cfg.init_contact_lock&&!tracking&&fr[0].body.contact.size()){first=fr[0];auto second=converge(state,linear,converge_integ,maxit,1/max_gain(self,free),tol,settings.trajectory.qp);state=std::move(second.state);result.info.second_initialization_iterations=second.iterations;}
 result.q.row(0)=state.q.transpose();for(size_t t=1;t<fr.size();++t){prev=entries(state.q,finger_q);if(!free)for(size_t k=0;k<finger_q.size();++k)state.q[finger_q[k]]=fr[t].fingers[k];Vector target=tracking?tracking->row(t).transpose().eval():Vector();Linearize lin=[&](const Vector&q){return rows(q,fr[t],self,free,prev,tracking?&target:nullptr).reduced;};double cost=0;for(int k=0;k<steps;++k){auto step_result=step(state,lin,integ,1/fps,settings.trajectory.qp);state=std::move(step_result.state);cost=step_result.cost;}result.info.costs.push_back(cost);result.q.row(t)=state.q.transpose();}
 const double run_s=elapsed(pass_start);const auto gap_start=BodyClock::now();
 result.info.floor_gap=gap(result.q);const double gap_s=elapsed(gap_start);
 result.info.full_floor_rows=full_floor;result.info.selected_pairs=std::count(last_mask.begin(),last_mask.end(),1);
 result.info.solve_s=run_s+gap_s;
 if(tracking)result.info.track_s=result.info.solve_s;
 else if(locked){result.info.pass2_s=result.info.solve_s;result.info.init_iters_pass2=result.info.initialization_iterations+result.info.second_initialization_iterations;}
 else {result.info.pass1_s=run_s;result.info.select_s=gap_s;result.info.init_iters=result.info.initialization_iterations+result.info.second_initialization_iterations;}
 return result;
}
void BodyStage::begin_clip(){
 auto&i=*impl_;
 i.full_floor=i.cfg.floor_sphere_rows<0||i.floor_cap()>=std::min(int(i.settings.floor_spheres.size()),i.settings.sphere_rows<0?int(i.settings.floor_spheres.size()):i.settings.sphere_rows);
 i.last_mask.clear();i.last_hmin.resize(0);i.last_broad_pairs=0;
}
BodyStageResult BodyStage::solve(std::span<const BodyStageFrame>fr,double fps,bool second){
 auto&i=*impl_;i.last_mask.clear();auto out=i.pass(fr,fps,nullptr,false,false,i.cfg.pass1_steps);
 if(!i.full_floor&&out.info.floor_gap<i.cfg.floor_rows_safe_m){
  const double retry_s=out.info.solve_s;i.full_floor=true;out=i.pass(fr,fps,nullptr,false,false,i.cfg.pass1_steps);
  out.info.floor_rows_resolve_s=retry_s;out.info.solve_s+=retry_s;
 }
 const auto selection_start=BodyClock::now();i.last_mask=i.select(out.q);const double selection_s=elapsed(selection_start);
 out.info.select_s=out.info.select_s.value_or(0.)+selection_s;
 out.info.solve_s=out.info.pass1_s.value()+out.info.select_s.value()+out.info.floor_rows_resolve_s;
 out.info.selected_pairs=std::count(i.last_mask.begin(),i.last_mask.end(),1);out.info.broad_pairs=i.last_broad_pairs;
 if(!second)return out;
 auto two=second_pass(fr,fps,out.q);
 // Preserve pass1 metadata even when the second collision pass runs.
 if(!two.info.pass2_s)return out;
 auto merged=out.info;merged.pass2_s=two.info.pass2_s;merged.init_iters_pass2=two.info.init_iters_pass2;
 merged.solve_s+=two.info.solve_s;merged.floor_rows_resolve_s+=two.info.floor_rows_resolve_s;
 merged.floor_gap=std::min(merged.floor_gap,two.info.floor_gap);merged.full_floor_rows=two.info.full_floor_rows;
 merged.selected_pairs=two.info.selected_pairs;merged.costs=std::move(two.info.costs);
 merged.initialization_iterations=two.info.initialization_iterations;
 merged.second_initialization_iterations=two.info.second_initialization_iterations;
 two.info=std::move(merged);return two;
}
BodyStageResult BodyStage::second_pass(std::span<const BodyStageFrame>fr,double fps,const Matrix&q){
 auto&i=*impl_;require(q.rows()==int(fr.size())&&q.cols()==i.robot.nq()&&q.rows()>0&&q.allFinite(),"body pass2 trajectory");
 if(std::none_of(i.last_mask.begin(),i.last_mask.end(),[](auto x){return x;})&&i.cfg.pass1_steps==i.cfg.steps_per_frame){BodyStageDiagnostics d;d.full_floor_rows=i.full_floor;d.floor_gap=i.gap(q);return {q,d};}
 Vector start=q.row(0);auto out=i.pass(fr,fps,&start,true,true,i.cfg.steps_per_frame);
 if(!i.full_floor&&out.info.floor_gap<i.cfg.floor_rows_safe_m){
  const double retry_s=out.info.solve_s;i.full_floor=true;out=i.pass(fr,fps,&start,true,true,i.cfg.steps_per_frame);
  out.info.floor_rows_resolve_s=retry_s;out.info.solve_s+=retry_s;out.info.pass2_s=out.info.solve_s;
 }
 return out;
}
BodyStageResult BodyStage::resolve(std::span<const BodyStageFrame>fr,double fps,const Matrix&q){
 auto&i=*impl_;require(q.rows()==int(fr.size())&&q.rows()>0&&q.cols()==i.robot.nq()&&q.allFinite(),"body resolve trajectory");
 Vector start=q.row(0);BodyStageResult out;double passes_s=0,selection_s=0,retry_s=0;
 for(int iteration=0;iteration<4;++iteration){
  out=i.pass(fr,fps,&start,true,true,i.cfg.steps_per_frame);passes_s+=out.info.solve_s;out.info.resolve_passes=iteration+1;
  if(!i.full_floor&&out.info.floor_gap<i.cfg.floor_rows_safe_m){retry_s+=out.info.solve_s;i.full_floor=true;continue;}
  const auto selection_start=BodyClock::now();auto mask=i.select(out.q);selection_s+=elapsed(selection_start);
  if(i.last_mask.empty())i.last_mask.assign(mask.size(),0);bool overlap=false;
  for(size_t k=0;k<mask.size();++k)if(mask[k]&&!i.last_mask[k]){i.last_mask[k]=1;overlap|=i.last_hmin[k]<0;}
  if(!overlap)break;
 }
 out.info.pass2_s=passes_s;out.info.select_s=selection_s;out.info.solve_s=passes_s+selection_s;
 out.info.floor_rows_resolve_s=retry_s;out.info.broad_pairs=i.last_broad_pairs;
 out.info.selected_pairs=std::count(i.last_mask.begin(),i.last_mask.end(),1);return out;
}
BodyStageResult BodyStage::track(const Matrix&q,std::span<const BodyStageFrame>fr,double fps){
 auto&i=*impl_;const auto selection_start=BodyClock::now();auto mask=i.select(q);
 if(i.last_mask.empty())i.last_mask.assign(mask.size(),0);for(size_t k=0;k<mask.size();++k)i.last_mask[k]|=mask[k];
 const double selection_s=elapsed(selection_start);Vector start=q.row(0);auto out=i.pass(fr,fps,&start,true,true,i.cfg.track_steps,&q);
 if(!i.full_floor&&out.info.floor_gap<i.cfg.floor_rows_safe_m){
  const double retry_s=out.info.solve_s;i.full_floor=true;out=i.pass(fr,fps,&start,true,true,i.cfg.track_steps,&q);
  out.info.floor_rows_resolve_s=retry_s;out.info.solve_s+=retry_s;
 }
 out.info.solve_s+=selection_s;out.info.track_s=out.info.solve_s;out.info.broad_pairs=i.last_broad_pairs;return out;
}
Matrix BodyStage::smooth_fingers(const Matrix&q,double fps)const{
 auto&i=*impl_;require(q.cols()==i.robot.nq()&&q.allFinite()&&fps>0&&std::isfinite(fps),"body finger smoothing inputs");if(q.rows()<3||i.finger_q.empty())return q;Matrix out=q;const int T=q.rows();Band band(T,1);double a=std::pow(i.cfg.joint_smooth_finger_acc*fps*fps,2),p=std::pow(i.cfg.joint_smooth_finger_prior,2);for(int t=0;t<T;++t)band.add(t,t,p);const double d[]{1,-2,1};for(int t=0;t<T-2;++t)for(int k=0;k<3;++k)for(int j=0;j<=k;++j)band.add(t+k,t+j,a*d[k]*d[j]);for(int k:i.finger_q){Vector x=band.solve(p*q.col(k));out.col(k)=x.cwiseMax(i.settings.lower[k-7]).cwiseMin(i.settings.upper[k-7]);}return out;
}
BodyStageResult BodyStage::smooth(const Matrix&q,std::span<const BodyStageFrame>fr,const Matrix&foot_w,double fps){
 const auto smooth_start=BodyClock::now();
 auto&i=*impl_;i.validate(fr,fps);require(q.rows()==int(fr.size())&&q.cols()==i.robot.nq()&&q.allFinite(),"body smooth trajectory");require(foot_w.rows()==q.rows()&&foot_w.cols()==2&&foot_w.allFinite(),"body foot weights");const int T=q.rows(),n=i.active.size();auto&cfg=i.cfg;Matrix qc=q;BodyStageDiagnostics info;
 Vector wa=Vector::Constant(n,cfg.smooth_w_acc);wa.head<3>().setConstant(cfg.smooth_w_pelvis_acc);wa.segment<3>(3).setConstant(cfg.smooth_w_rot_acc);wa*=fps*fps;Vector prior=Vector::Constant(n,cfg.smooth_w_prior);prior.segment<3>(3)*=cfg.smooth_prior_base_rot;std::vector<unsigned char>arm_col(n,0);for(int j=6;j<n;++j){auto&name=i.robot.joint_order()[i.active[j]-6];if(name.starts_with("waist_"))prior[j]*=cfg.smooth_prior_waist;arm_col[j]=name.find("_shoulder_")!=std::string::npos||name.find("_elbow_")!=std::string::npos||name.find("_wrist_")!=std::string::npos;}prior=prior.array().square().matrix();
 std::vector<Matrix>Js(T);std::vector<Vector>hs(T);std::vector<std::array<Vec3,2>>foot_ref(T);std::vector<unsigned char>bind(T,0);std::vector<double>soft(T,0);bool elbow_on=cfg.elbow.weight_cm>0&&std::any_of(fr.begin(),fr.end(),[](auto&f){return f.elbow_directions.has_value();});ArmColumns arms{};if(elbow_on)arms=arm_columns(i.robot.joint_order(),i.active);bool knee_on=cfg.smooth_w_knee_deg>0&&std::any_of(fr.begin(),fr.end(),[](auto&f){return f.knee_flex.has_value();});std::array<int,2>knees{};if(knee_on)knees=knee_columns(i.robot.joint_order(),i.active);
 const int iterations=cfg.smooth_iters+(elbow_on?cfg.elbow.extra_iters:0);const double deg=180/std::numbers::pi;
 for(int iteration=0;iteration<iterations;++iteration){
  std::vector<RobotPose>poses;for(int t=0;t<T;++t)poses.push_back(i.robot.forward(qc.row(t).transpose()));
  if(iteration==0){for(int t=0;t<T;++t){for(int k=0;k<2;++k)foot_ref[t][k]=i.robot.frame(poses[t],i.bind.foot_links[k]).topRightCorner<3,1>();auto sc=i.self_rows(qc.row(t).transpose(),poses[t],true);Js[t]=-cols(sc.G,i.active);hs[t]=sc.h;bind[t]=hs[t].size()&&hs[t].minCoeff()<cfg.smooth_sc_bind_m;}auto blend=contact_blend(bind,cfg.contact_ramp/2);for(int t=0;t<T;++t)soft[t]=blend[t];info.smoothing_bind_frames=std::count(bind.begin(),bind.end(),1);}
  Matrix y=Matrix::Zero(T,n);for(int t=0;t<T;++t){y.row(t).head<3>()=qc.row(t).head<3>();for(int j=6;j<n;++j)y(t,j)=qc(t,i.active[j]+1);if(t)y.row(t).segment<3>(3)=y.row(t-1).segment<3>(3)+difference(qc.row(t-1).transpose(),qc.row(t).transpose()).segment<3>(3).transpose();}
  Band base(T,n);Vector g=Vector::Zero(T*n),g0=Vector::Zero(T*n);std::vector<Matrix> diagonal_blocks(T);
  auto temporal=[&](int t,std::span<const double>d,int col,double w2){double residual=0;for(size_t k=0;k<d.size();++k)residual+=d[k]*y(t+k,col);for(size_t k=0;k<d.size();++k){g[(t+k)*n+col]-=d[k]*w2*residual;for(size_t j=0;j<=k;++j)base.add((t+k)*n+col,(t+j)*n+col,d[k]*d[j]*w2);}};
  const double acc[]{1,-2,1},vel[]{-1,1};for(int t=T-3;t>=0;--t)for(int j=0;j<n;++j)temporal(t,acc,j,wa[j]*wa[j]);for(int t=0;t<T-1;++t)for(int j=0;j<n;++j)temporal(t,vel,j,std::pow(cfg.smooth_w_vel*fps,2));
  std::vector<Matrix>Jz(T),Jh(T);std::vector<Vector>z(T);std::vector<Vec3>Ph(T);std::vector<std::vector<unsigned char>>on_f(T),on_s(T);
  for(int t=0;t<T;++t){auto&p=poses[t];const auto&f=fr[t];NormalBlock block{Matrix::Zero(n,n),Vector::Zero(n)};block.g=prior.cwiseProduct(entries(difference(qc.row(t).transpose(),q.row(t).transpose()),i.active));
   auto add=[&](const Matrix&J,const Vector&r,const Vector&w2){auto a=body_normal(J,w2,r);block.H+=a.H;block.g-=a.g;};
   ElbowFrame ef;Matrix palmJ(12,n),footJ(12,n),swingJ(6,n);Vector palmR(12),palmW(12),footW(12),swingR(6),swingW(6);
   for(int k=0;k<2;++k){auto palm=pose_rows(i.robot,p,i.bind.wrist_links[k],i.bind.palm_mounts[k],f.palms[k],1,1,1,true);Matrix J=cols(palm.J,i.active);ef.palm_jacobians[k]=J;Vector w(6);w.head<3>().setConstant(1000*cfg.smooth_w_palm_mm);w.tail<3>().setConstant(deg*cfg.smooth_w_palm_deg);w*=f.palm_weights[k]*(1-(1-cfg.smooth_sc_palm_scale)*soft[t]);palmJ.middleRows(6*k,6)=J;palmR.segment(6*k,6)=-palm.desired;palmW.segment(6*k,6)=w.array().square().matrix();
    Matrix Jf=cols(i.robot.jacobian(p,i.bind.foot_links[k]),i.active);w.head<3>().setConstant(1000*cfg.smooth_w_foot_mm*foot_w(t,k));w.tail<3>().setConstant(deg*cfg.smooth_w_foot_mm*foot_w(t,k));footJ.middleRows(6*k,6)=Jf;footW.segment(6*k,6)=w.array().square().matrix();Vec3 pf=i.robot.frame(p,i.bind.foot_links[k]).topRightCorner<3,1>();swingJ.middleRows(3*k,3)=Jf.topRows(3);swingR.segment<3>(3*k)=pf-foot_ref[t][k];swingW.segment<3>(3*k).setConstant(std::pow(1000*cfg.smooth_w_swing_mm*(1-std::clamp(foot_w(t,k),0.,1.)),2));
   }
   add(palmJ,palmR,palmW);add(footJ,Vector::Zero(12),footW);block.H.diagonal().array()+=prior.array()+cfg.smooth_damping*cfg.smooth_damping;add(swingJ,swingR,swingW);
   if(cfg.smooth_w_pelvis_mm>0){double w=1000*cfg.smooth_w_pelvis_mm;if(cfg.smooth_hip_centre&&f.hip_xy){auto hip=hip_centre(i.robot,p,i.bind.hip_links,i.active);add_hip_centre_rows(block,hip.position,hip.jacobian,*f.hip_xy,w);}else if(f.pelvis_xy){block.H(0,0)+=w*w;block.H(1,1)+=w*w;block.g.head<2>()-=w*w*(y.row(t).head<2>().transpose()-*f.pelvis_xy);}}
   if(knee_on&&f.knee_flex)add_knee_rows(block,y.row(t).transpose(),knees,*f.knee_flex,cfg.smooth_w_knee_deg);
   for(int side=0;side<2;++side)if(elbow_on){auto& links=i.bind.arm_links[side];ef.arms[side]={i.robot.frame(p,links[0]).topRightCorner<3,1>(),i.robot.frame(p,links[1]).topRightCorner<3,1>(),cols(i.robot.jacobian(p,links[0]).topRows(3),i.active),cols(i.robot.jacobian(p,links[1]).topRows(3),i.active)};}
   if(elbow_on&&f.elbow_directions&&iteration>=cfg.elbow.start_iter){std::array<Vec3,2>targets=*f.elbow_directions;Mat3 torso=i.robot.frame(p,i.bind.torso_link).topLeftCorner<3,3>();for(int side=0;side<2;++side){if(f.elbow_torso)targets[side]=target_direction(targets[side],*f.elbow_torso,torso);if(iteration>=iterations-cfg.elbow.hold_iters)targets[side]=unit(ef.arms[side].elbow-ef.arms[side].shoulder);}Eigen::Vector2d weights=(100*cfg.elbow.weight_cm)*f.elbow_weights;weights*=1-(1-cfg.elbow.bind_scale)*soft[t];add_elbow_rows(block,ef,arms,targets,weights);}
   if(f.trunk_rotations&&cfg.smooth_w_trunk_deg>0){Matrix Jr(6,n);Vector er(6);for(int k=0;k<2;++k){auto link=k?i.bind.torso_link:i.robot.root_link();Pose target=i.robot.frame(p,link);target.topLeftCorner<3,3>()=(*f.trunk_rotations)[k];auto rows=pose_rows(i.robot,p,link,Pose::Identity(),target,1,0,1);Jr.middleRows(3*k,3)=cols(rows.J.bottomRows(3),i.active);er.segment<3>(3*k)=-rows.desired.tail(3);}add(Jr,er,Vector::Constant(6,std::pow(deg*cfg.smooth_w_trunk_deg,2)));}
   Ph[t]=i.robot.point_position(p,i.bind.torso_link,i.bind.head_centre);Jh[t]=cols(i.robot.jacobian(p,i.bind.torso_link,i.bind.head_centre).topRows(3),i.active);add(Jh[t],Ph[t]-f.head.topRightCorner<3,1>(),Vector::Constant(3,std::pow(f.head_weight*1000*cfg.smooth_w_head_mm,2)));
   if(f.arm_directions&&cfg.smooth_w_arm_dir_cm>0){Matrix Jv(12,n);Vector r(12),w(12);for(int side=0;side<2;++side){std::array<Vec3,3>pa;std::array<Matrix,3>ja;for(int k=0;k<3;++k){pa[k]=i.robot.frame(p,i.bind.arm_links[side][k]).topRightCorner<3,1>();ja[k]=cols(i.robot.jacobian(p,i.bind.arm_links[side][k]).topRows(3),i.active);}for(int k=0;k<2;++k){int row=6*side+3*k;Vec3 v=pa[k+1]-pa[k];double length=std::sqrt((v[0]*v[0]+v[1]*v[1])+v[2]*v[2]);Jv.middleRows(row,3)=ja[k+1]-ja[k];r.segment<3>(row)=v-length*(*f.arm_directions)[side][k];w.segment<3>(row).setConstant(f.arm_direction_weights2[side]);}}auto a=body_normal(Jv,w,r);double scale=std::pow(100*cfg.smooth_w_arm_dir_cm,2);block.H+=scale*a.H;block.g-=scale*a.g;}

   int floor_count=0;for(auto&link:i.settings.floor_points)floor_count+=link.points.size();Jz[t].resize(floor_count,n);z[t].resize(floor_count);int row=0;for(auto&link:i.settings.floor_points)for(auto&point:link.points){z[t][row]=i.robot.point_position(p,link.link,point).z();Jz[t].row(row)=cols(i.robot.jacobian(p,link.link,point),i.active).row(2);++row;}
   on_f[t].resize(z[t].size());on_s[t].resize(hs[t].size());for(int k=0;k<z[t].size();++k)on_f[t][k]=z[t][k]<.5*i.settings.floor_margin;for(int k=0;k<hs[t].size();++k)on_s[t][k]=hs[t][k]<0;
   diagonal_blocks[t]=std::move(block.H);g0.segment(t*n,n)=block.g;
  }
  if(cfg.smooth_w_head_vel>0){std::vector<Matrix> Hd(T,Matrix::Zero(n,n));Vector gh=Vector::Zero(T*n);std::vector<Vector>gb(T-1,Vector::Zero(n));std::vector<Matrix>bb(T-1,Matrix::Zero(n,n));
   for(int t=0;t<T-1;++t)if(fr[t].head_still_human&&fr[t+1].head_still_human){double w2=std::pow(cfg.smooth_w_head_vel*fps*std::min(fr[t].head_still_weight,fr[t+1].head_still_weight),2);Vec3 r=(Ph[t+1]-Ph[t])-(*fr[t+1].head_still_human-*fr[t].head_still_human);Matrix aa=Matrix::Zero(n,n),ab=aa;Vector ga=Vector::Zero(n);
    for(int a=0;a<n;++a){for(int k=0;k<3;++k){ga[a]+=(w2*Jh[t](k,a))*r[k];gb[t][a]+=(w2*Jh[t+1](k,a))*r[k];}for(int b=0;b<n;++b)for(int k=0;k<3;++k){aa(a,b)+=(w2*Jh[t](k,a))*Jh[t](k,b);bb[t](a,b)+=(w2*Jh[t+1](k,a))*Jh[t+1](k,b);ab(a,b)+=(w2*Jh[t](k,a))*Jh[t+1](k,b);}}
    Hd[t]+=aa;gh.segment(t*n,n)+=ga;base.next(t,-ab);
   }
   for(int t=0;t<T-1;++t){Hd[t+1]+=bb[t];gh.segment((t+1)*n,n)-=gb[t];}for(int t=0;t<T;++t)diagonal_blocks[t]+=Hd[t];g+=gh;
  }
  if(cfg.smooth_head_still_arm_acc!=1){Matrix temporal_extra=Matrix::Zero(T,T);Vector extra_g=Vector::Zero(T*n);
   for(int t=T-3;t>=0;--t){double f=1+(cfg.smooth_head_still_arm_acc-1)*fr[t+1].head_still_weight,m=std::max(0.,f*f-1);for(int k=0;k<3;++k)for(int j=0;j<3;++j)temporal_extra(t+k,t+j)+=(acc[k]*m)*acc[j];for(int j=0;j<n;++j)if(arm_col[j]){double r=(y(t,j)-2*y(t+1,j))+y(t+2,j);double weighted=(r*m)*(wa[j]*wa[j]);for(int k=0;k<3;++k)extra_g[(t+k)*n+j]-=acc[k]*weighted;}}
   for(int t=0;t<T;++t)for(int k=std::max(0,t-2);k<=t;++k)for(int j=0;j<n;++j)if(arm_col[j])base.add(t*n+j,k*n+j,temporal_extra(t,k)*(wa[j]*wa[j]));g+=extra_g;
  }
  Vector d;
  for(int round=0;round<cfg.smooth_active_rounds;++round){Band system=base;Vector rhs=g0;for(int t=0;t<T;++t){auto floor=body_active_rows(Jz[t],on_f[t],std::pow(1000*cfg.smooth_w_floor_mm,2),(z[t].array()-.5*i.settings.floor_margin).matrix());auto self=body_active_rows(Js[t],on_s[t],std::pow(1000*cfg.smooth_w_self_mm,2),hs[t]);Matrix diagonal=(diagonal_blocks[t]+floor.H).eval();diagonal+=self.H;system.diagonal(t,diagonal);rhs.segment(t*n,n)-=floor.g;rhs.segment(t*n,n)-=self.g;}rhs+=g;d=system.solve(rhs);bool changed=false;for(int t=0;t<T;++t){Vector zp=z[t]+Jz[t]*d.segment(t*n,n),hp=hs[t]+Js[t]*d.segment(t*n,n);for(int k=0;k<zp.size();++k)if(!on_f[t][k]&&zp[k]<.5*i.settings.floor_margin-1e-4){on_f[t][k]=1;changed=true;}for(int k=0;k<hp.size();++k)if(!on_s[t][k]&&hp[k]<-1e-4){on_s[t][k]=1;changed=true;}}if(!changed)break;}
  for(int t=0;t<T;++t){// NumPy smooth feedback uses row-major GEMV, not Eigen's product reduction.
#ifdef HTMR_HOI_BODY_NUMPY
Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> jr=Js[t];
Vector product=Vector::Zero(jr.rows());
if(jr.rows()&&jr.cols())scipy_cblas_dgemv64_(101,111,jr.rows(),jr.cols(),1,jr.data(),jr.cols(),d.data()+t*n,1,0,product.data(),1);
hs[t]+=product;
#else
hs[t]+=Js[t]*d.segment(t*n,n);
#endif
Vector v=Vector::Zero(i.robot.nv());for(int j=0;j<n;++j)v[i.active[j]]=d[t*n+j];qc.row(t)=smooth_integrate(qc.row(t).transpose(),v).transpose();}
 }
 for(int t=0;t<T;++t)for(int j=7;j<qc.cols();++j)qc(t,j)=std::clamp(qc(t,j),i.settings.lower[j-7],i.settings.upper[j-7]);info.full_floor_rows=i.full_floor;info.floor_gap=i.gap(qc);info.selected_pairs=std::count(i.last_mask.begin(),i.last_mask.end(),1);info.smooth_s=elapsed(smooth_start);info.solve_s=*info.smooth_s;return {qc,info};
} // namespace htmr::emr::hoi

} // namespace htmr::emr::hoi
