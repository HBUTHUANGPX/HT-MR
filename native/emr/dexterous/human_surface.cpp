#include "human_surface.hpp"
#include "hand_labels.hpp"
#include "umr/smplx.hpp"
#include "umr/body_reductions.hpp"
#include <ATen/TensorIndexing.h>
#include <ATen/core/grad_mode.h>
#include <algorithm>
#include <cctype>
#include <numeric>
namespace htmr::emr {
namespace {
using at::indexing::Slice;
using V=Eigen::Vector3d;
void need(bool b,const char*s){if(!b)throw std::invalid_argument(s);}
V unit(const V&v){return v/std::max(v.norm(),1e-12);}
at::Tensor rotations(const at::Tensor&v){
 auto angle=at::norm(v+1e-8,2,{1},true),d=v/angle;
 auto x=d.slice(1,0,1),y=d.slice(1,1,2),z=d.slice(1,2,3),zero=at::zeros({v.size(0),1},v.options());
 auto K=at::cat({zero,-z,y,z,zero,-x,-y,x,zero},1).view({v.size(0),3,3});
 return at::eye(3,v.options()).unsqueeze(0)+at::sin(angle).unsqueeze(1)*K+(1-at::cos(angle).unsqueeze(1))*at::bmm(K,K);
}
Eigen::Matrix3d palm(const std::array<V,21>&kp){
 V f=unit(kp[9]-kp[0]),a=kp[17]-kp[5];a=unit(a-a.dot(f)*f);
 Eigen::Matrix3d W;W.col(0)=f;W.col(1)=a;W.col(2)=f.cross(a);return W;
}
std::array<V,21> keypoints(const SmplxHandBodySurface&b,const std::string&side,const std::array<int,5>&tips){
 std::array<V,21> kp;auto map=smplx_hand_keypoint_map(side,tips);
 for(int k=0;k<21;++k)kp[k]=map.joints[k].empty()?b.vertices[0][map.keypoint_vertices[k]]:b.motion.positions[b.motion.index(map.joints[k])];return kp;
}
}
SmplxHandBodySurface smplx_hand_body_surface(const SmplxParams&p,const std::filesystem::path&root,int batch,SmplxHandReductionProfile profile){
 at::NoGradGuard guard;need(batch>0&&p.poses.rows()>0&&p.poses.cols()==165,"invalid full SMPL-X pose/batch");
 need(p.translation.rows()==p.poses.rows()&&p.translation.cols()==3,"SMPL-X translation shape");
 auto gender=p.gender;std::transform(gender.begin(),gender.end(),gender.begin(),[](unsigned char c){return std::toupper(c);});
 auto data=umr::load_cache(root/"smplx"/("SMPLX_"+gender+".npz"));
 auto field=[&](const char*name){for(auto&[key,a]:data)if(key==name)return umr::array_tensor(a);throw std::invalid_argument(std::string("SMPL-X missing ")+name);};
 auto floating=[&](const char*name){return field(name).to(at::kFloat).to(at::kDouble);};
 auto base=p.template_vertices?umr::array_tensor(*p.template_vertices).to(at::kDouble):floating("v_template");
 auto dirs=field("shapedirs");int64_t nb=std::max<int64_t>(p.betas.size(),1),available=dirs.size(2)<300?10:300;
 need(nb<=available,"too many SMPL-X shape coefficients");
 auto shape=dirs.slice(2,0,nb).to(at::kFloat).contiguous().to(at::kDouble);
 int64_t es=dirs.size(2)<400?10:300;
 auto exprdirs=dirs.slice(2,es,es+10).to(at::kFloat).contiguous().to(at::kDouble);
 auto combined=at::cat({shape,exprdirs},-1),reg=floating("J_regressor"),weights=floating("weights");
 auto pd=field("posedirs");pd=pd.reshape({-1,pd.size(2)}).t().to(at::kFloat).to(at::kDouble);
 auto parent=field("kintree_table").select(0,0).to(at::kLong).contiguous();parent[0]=-1;
 auto opts=at::TensorOptions().dtype(at::kDouble);auto mean=at::zeros({55,3},opts);
 if(!p.flat_hand_mean){mean.slice(0,25,40).copy_(field("hands_meanl").reshape({15,3}));mean.slice(0,40,55).copy_(field("hands_meanr").reshape({15,3}));}
 auto beta=at::zeros({1,nb},opts);for(int64_t k=0;k<p.betas.size();++k)beta.data_ptr<double>()[k]=p.betas[k];
 const int64_t T=p.poses.rows(),N=base.size(0);auto expression=at::zeros({T,10},opts);
 if(p.expression){auto e=umr::array_tensor(*p.expression).to(at::kDouble);need(e.dim()==2&&e.size(0)==T&&e.size(1)<=10,"expression shape");expression.slice(1,0,e.size(1)).copy_(e);}
 need(base.dim()==2&&base.size(1)==3&&reg.size(0)==55&&weights.size(0)==N&&weights.size(1)==55,"SMPL-X model dimensions");
 SmplxHandBodySurface out;out.motion=smplx_motion(p,root,batch);out.vertices.resize(T,HandPoints(N));
 auto faces=field("f").to(at::kLong).contiguous(),part=weights.argmax(1).contiguous();
 for(int64_t v=0;v<N;++v)out.skinning_part.push_back(part.data_ptr<int64_t>()[v]);
 for(int64_t f=0;f<faces.size(0);++f)out.faces.emplace_back(faces.data_ptr<int64_t>()[3*f],faces.data_ptr<int64_t>()[3*f+1],faces.data_ptr<int64_t>()[3*f+2]);
 for(int64_t start=0;start<T;start+=batch){int64_t B=std::min<int64_t>(batch,T-start);
  auto pose=at::from_blob(const_cast<double*>(p.poses.data()+165*start),{B,55,3},opts)+mean;
  auto components=at::cat({beta.expand({B,-1}),expression.slice(0,start,start+B)},-1);
  auto shaped=base+at::einsum("bl,mkl->bmk",{components,combined});
  // Original hand loading uses SMPL-X's vertices2joints in the ambient Torch
  // thread context. The body-only local-MKL-thread profile changes rest-pose
  // apex selection and partial-batch vertices; it must not leak into this path.
  auto joints=profile==SmplxHandReductionProfile::ProductionAmbient
      ? at::einsum("bik,ji->bjk",{shaped,reg})
      : umr::body_joint_regression(shaped,reg);
  auto R=rotations(pose.reshape({-1,3})).view({B,55,3,3});
  auto feature=(R.slice(1,1)-at::eye(3,opts)).view({B,-1});
  auto posed=at::matmul(feature,pd).view({B,N,3})+shaped;
  auto jc=joints.unsqueeze(-1),relative=jc.clone();relative.slice(1,1).sub_(jc.index_select(1,parent.slice(0,1)));
  auto local=at::cat({at::constant_pad_nd(R.reshape({-1,3,3}),{0,0,0,1},0),at::constant_pad_nd(relative.reshape({-1,3,1}),{0,0,0,1},1)},2).reshape({B,55,4,4});
  std::vector<at::Tensor> chain{local.select(1,0)};for(int j=1;j<55;++j)chain.push_back(at::matmul(chain.at(parent.data_ptr<int64_t>()[j]),local.select(1,j)));
  auto transforms=at::stack(chain,1);
  auto adjusted=transforms-at::constant_pad_nd(at::matmul(transforms,at::constant_pad_nd(jc,{0,0,0,1},0)),{3,0,0,0,0,0,0,0},0);
  auto skin=at::matmul(weights.unsqueeze(0).expand({B,-1,-1}),adjusted.view({B,55,16})).view({B,N,4,4});
  auto v=at::matmul(skin,at::cat({posed,at::ones({B,N,1},opts)},2).unsqueeze(-1)).index({Slice(),Slice(),Slice(0,3),0});
  auto tr=at::from_blob(const_cast<double*>(p.translation.data()+3*start),{B,3},opts);
  auto verts=(v+tr.unsqueeze(1)).contiguous();auto world=(transforms.index({Slice(),Slice(),Slice(0,3),3})+tr.unsqueeze(1)).contiguous();
  for(int64_t t=0;t<B;++t){for(int64_t v=0;v<N;++v)for(int k=0;k<3;++k)out.vertices[start+t][v][k]=verts.data_ptr<double>()[(t*N+v)*3+k];for(int j=0;j<55;++j)for(int k=0;k<3;++k)out.motion.positions[(start+t)*55+j][k]=world.data_ptr<double>()[(t*55+j)*3+k];}
 }
 return out;
}
NativeHumanHandInput smplx_hand_input(const SmplxParams&p,const std::filesystem::path&root,const std::string&side,int batch,SmplxHandReductionProfile profile){
 need(side=="left"||side=="right","invalid hand side");auto full=smplx_hand_body_surface(p,root,batch,profile);
 SmplxParams rp=p;rp.poses.setZero(1,165);rp.translation.setZero(1,3);rp.flat_hand_mean=true;rp.expression.reset();auto rest=smplx_hand_body_surface(rp,root,1,profile);
 const bool left=side=="left";const int base=left?25:40,wrist=left?20:21;
 const std::array<int,5> tips=left?std::array<int,5>{5361,4933,5058,5169,5286}:std::array<int,5>{8079,7669,7794,7905,8022};
 auto kp=keypoints(rest,side,tips);auto W=palm(kp);NativeHumanHandInput out;out.motion=std::move(full.motion);
 std::vector<int> inverse(full.skinning_part.size(),-1);std::array<int,15> region;const int order[5]={4,0,1,3,2};
 for(int f=0;f<5;++f)for(int j=0;j<3;++j)region[order[f]*3+j]=f*3+j;
 Eigen::Matrix<double,4,3> knuckles;for(int f=0;f<4;++f)knuckles.row(f)=(W.transpose()*(kp[5+4*f]-kp[0])).transpose();
 std::array<int,4> sorted{0,1,2,3};std::sort(sorted.begin(),sorted.end(),[&](int a,int b){return knuckles(a,1)<knuckles(b,1);});
 for(size_t v=0;v<full.skinning_part.size();++v){int part=full.skinning_part[v];if(part!=wrist&&(part<base||part>=base+15))continue;
  inverse[v]=out.body_vertex_ids.size();out.body_vertex_ids.push_back(v);int r;
  if(part!=wrist)r=region[part-base];else{V loc=W.transpose()*(rest.vertices[0][v]-kp[0]);double front=knuckles(sorted[0],0);
   if(loc[1]>=knuckles(sorted[3],1))front=knuckles(sorted[3],0);
   else for(int j=0;j<3;++j){int a=sorted[j],b=sorted[j+1];if(loc[1]>=knuckles(a,1)&&loc[1]<knuckles(b,1)){front=knuckles(a,0)+(loc[1]-knuckles(a,1))*(knuckles(b,0)-knuckles(a,0))/(knuckles(b,1)-knuckles(a,1));break;}}
   r=loc[1]>=.5*(knuckles(2,1)+knuckles(3,1))?17:loc[0]>=.75*front?16:15;}
  out.surface.regions.push_back(r);
 }
 for(auto&f:full.faces)if(inverse[f[0]]>=0&&inverse[f[1]]>=0&&inverse[f[2]]>=0)out.surface.faces.emplace_back(inverse[f[0]],inverse[f[1]],inverse[f[2]]);
 out.surface.vertices.resize(full.vertices.size());for(size_t t=0;t<full.vertices.size();++t)for(int v:out.body_vertex_ids)out.surface.vertices[t].push_back(full.vertices[t][v]);
 std::array<int,5> localtips;for(int f=0;f<5;++f){need(tips[f]<int(inverse.size())&&inverse[tips[f]]>=0,"SMPL-X fingertip absent from skinning-selected hand");localtips[f]=inverse[tips[f]];}
 out.mapping=smplx_hand_keypoint_map(side,localtips);
 HandPoints normals(out.body_vertex_ids.size(),V::Zero());for(auto&f:out.surface.faces){auto&a=rest.vertices[0][out.body_vertex_ids[f[0]]];V n=(rest.vertices[0][out.body_vertex_ids[f[1]]]-a).cross(rest.vertices[0][out.body_vertex_ids[f[2]]]-a);for(int j=0;j<3;++j)normals[f[j]]+=n;}
 std::array<V,18> ref;const double sign=left?-1.:1.;for(int r=0;r<15;++r){int k=1+4*(r/3)+r%3;V axis=unit(kp[k+1]-kp[k]);ref[r]=unit(sign*(-W.col(1)).cross(axis));}for(int r=15;r<18;++r)ref[r]=sign*W.col(2);
 V toward=unit(kp[5]-kp[2]);for(int j=0;j<3;++j){V axis=unit(kp[2+j]-kp[1+j]),d=sign*W.col(2)+.5*toward;ref[j]=unit(d-d.dot(axis)*axis);}
 out.surface.palmar=std::vector<bool>(normals.size());for(size_t v=0;v<normals.size();++v)(*out.surface.palmar)[v]=unit(normals[v]).dot(ref[out.surface.regions[v]])>.3;
 HandPoints flat;std::vector<int> parts;for(int v:out.body_vertex_ids){flat.push_back(rest.vertices[0][v]);parts.push_back(full.skinning_part[v]==wrist?0:full.skinning_part[v]-base+1);}
 auto labels=label_mano_hand_surface(flat,kp,out.surface.faces,parts,side);
 out.surface.regions=std::move(labels.regions);out.surface.palmar=std::move(labels.palmar);out.surface.apex_vertices=labels.apex_vertices;
 return out;
}
}
