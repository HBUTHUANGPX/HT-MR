#include "object_geometry.hpp"
#include "emr/human/scipy_math.hpp"
#include "ckdtree_decl.h"
extern "C" {
#include <libqhull_r/qhull_ra.h>
}
#include <algorithm>
#include <array>
#include <cstdio>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace htmr::emr::hoi {
namespace {
void require(bool ok,const char*message){if(!ok)throw std::invalid_argument(message);}
HullSupport fallback(std::span<const Vec3> p){
  HullSupport out{Points(p.begin(),p.end()),{},true};out.indices.resize(p.size());
  std::iota(out.indices.begin(),out.indices.end(),0);return out;
}
struct QhullState {
  qhT state{};
  QhullState(FILE* errors){qh_zero(&state,errors);}
  ~QhullState(){qh_freeqhull(&state,!qh_ALL);int current=0,total=0;qh_memfreeshort(&state,&current,&total);}
};
struct CloseFile {void operator()(FILE* file)const{std::fclose(file);}};
class VertexTree {
public:
  explicit VertexTree(std::span<const Vec3> points):data_(points.size()*3),indices_(points.size()){
    require(!points.empty(),"HOI vertex tree requires a nonempty mesh");
    std::iota(indices_.begin(),indices_.end(),0);
    for(int k=0;k<3;++k){mins_[k]=maxes_[k]=points[0](k);for(size_t i=0;i<points.size();++i){
      require(points[i].allFinite(),"HOI nonfinite tree vertex");data_[3*i+k]=points[i](k);
      mins_[k]=std::min(mins_[k],points[i](k));maxes_[k]=std::max(maxes_[k],points[i](k));
    }}
    tree_.tree_buffer=&nodes_;tree_.raw_data=data_.data();tree_.n=points.size();tree_.m=3;
    tree_.leafsize=16;tree_.raw_maxes=maxes_.data();tree_.raw_mins=mins_.data();tree_.raw_indices=indices_.data();
    tree_.raw_boxsize_data=nullptr;auto lo=mins_,hi=maxes_;
    build_ckdtree(&tree_,0,tree_.n,hi.data(),lo.data(),1,1);
    tree_.ctree=nodes_.data();tree_.size=nodes_.size();
    for(auto&node:nodes_)if(node.split_dim==-1){node.less=nullptr;node.greater=nullptr;}
      else{node.less=nodes_.data()+node._less;node.greater=nodes_.data()+node._greater;}
  }
  VertexTree(const VertexTree&)=delete;
  VertexTree& operator=(const VertexTree&)=delete;
  const std::array<double,3>& mins()const{return mins_;}
  const std::array<double,3>& maxes()const{return maxes_;}
  std::vector<double> query(std::span<const Vec3> points,double upper)const{
    std::vector<double> coordinates;coordinates.reserve(points.size()*3);
    for(const auto&p:points){require(p.allFinite(),"HOI nonfinite hand query");for(int k=0;k<3;++k)coordinates.push_back(p(k));}
    std::vector<double> distances(points.size());std::vector<intptr_t> indices(points.size());const intptr_t k=1;
    if(!points.empty())query_knn(&tree_,distances.data(),indices.data(),coordinates.data(),points.size(),&k,1,1,0.,2.,upper);
    return distances;
  }
private:
  ckdtree tree_{};
  std::vector<double> data_;
  std::vector<intptr_t> indices_;
  std::vector<ckdtreenode> nodes_;
  std::array<double,3> mins_{},maxes_{};
};
// NumPy's default linear quantile, including its stable upper-half interpolation.
std::array<double,15> quantile_cuts(std::vector<double> values){
  std::sort(values.begin(),values.end());std::array<double,15> out{};
  for(int k=1;k<16;++k){const double index=(values.size()-1)*(double(k)/16.);const size_t a=static_cast<size_t>(index),b=std::min(a+1,values.size()-1);const double t=index-a,diff=values[b]-values[a];out[k-1]=t<.5?values[a]+diff*t:values[b]-diff*(1-t);}
  return out;
}
}
HullSupport hull_support(std::span<const Vec3> points){
  if(points.size()<4)return fallback(points);
  require(points.size()<=static_cast<size_t>(std::numeric_limits<int>::max()),"HOI mesh exceeds Qhull integer capacity");
  std::vector<double> coordinates;coordinates.reserve(points.size()*3);
  for(const auto&p:points){if(!p.allFinite())return fallback(points);for(int k=0;k<3;++k)coordinates.push_back(p(k));}
  std::unique_ptr<FILE,CloseFile> errors(std::tmpfile());
  if(!errors)throw std::runtime_error("HOI could not create Qhull diagnostics stream");
  QhullState owner(errors.get());qhT*qh=&owner.state;char flags[]="qhull i Qt";
  const int code=qh_new_qhull(qh,3,static_cast<int>(points.size()),coordinates.data(),False,flags,nullptr,errors.get());
  if(code)return fallback(points); // original catches QhullError, preserving all mesh vertices
  HullSupport out;vertexT*vertex;
  FORALLvertices {const int index=qh_pointid(qh,vertex->point);if(index<0 || static_cast<size_t>(index)>=points.size())throw std::runtime_error("Qhull returned invalid mesh index");out.indices.push_back(index);}
  std::sort(out.indices.begin(),out.indices.end());
  for(auto i:out.indices)out.vertices.push_back(points[i]);
  return out;
}
struct ObjectGeometry::Impl {
  MeshClip raw;
  ObjectClip prepared;
  std::vector<HullSupport> supports;
  std::vector<std::unique_ptr<VertexTree>> trees;
  explicit Impl(MeshClip clip):raw(std::move(clip)){
    const size_t T=raw.object_poses.size();require(T==0 || !raw.parts.empty(),"HOI mesh clip has no parts");
    require(std::isfinite(raw.fps)&&raw.fps>0,"HOI mesh clip fps");
    for(const auto&p:raw.object_poses)require(p.allFinite(),"HOI nonfinite object pose");
    prepared.object_poses=raw.object_poses;prepared.table=raw.table;prepared.fps=raw.fps;
    for(const auto&part:raw.parts){require(part.poses.size()==T,"HOI mesh part frame count");for(const auto&p:part.poses)require(p.allFinite(),"HOI nonfinite part pose");
      supports.push_back(hull_support(part.vertices));
      prepared.parts.push_back({supports.back().vertices,part.poses});
      trees.push_back(std::make_unique<VertexTree>(part.vertices));
    }
  }
};
ObjectGeometry::ObjectGeometry(MeshClip clip):impl_(std::make_unique<Impl>(std::move(clip))){}
ObjectGeometry::~ObjectGeometry()=default;
ObjectGeometry::ObjectGeometry(ObjectGeometry&&)noexcept=default;
ObjectGeometry& ObjectGeometry::operator=(ObjectGeometry&&)noexcept=default;
const ObjectClip&ObjectGeometry::clip()const{return impl_->prepared;}
const std::vector<HullSupport>&ObjectGeometry::hulls()const{return impl_->supports;}
Vector ObjectGeometry::hand_distance(std::span<const Points> hands,std::span<const unsigned char> mask,double upper)const{
  const auto&raw=impl_->raw;const size_t T=raw.object_poses.size();
  require(hands.size()==T&&(mask.empty()||mask.size()==T),"HOI hand/mask frame count");
  require(!std::isnan(upper)&&upper>=0,"HOI invalid nearest-distance upper bound");
  Vector output=Vector::Constant(T,std::numeric_limits<double>::infinity());
  std::vector<size_t> frames;for(size_t t=0;t<T;++t)if(mask.empty()||mask[t])frames.push_back(t);
  if(frames.empty())return output;
  const size_t count=hands[0].size();require(count>0,"HOI empty hand vertices");
  for(const auto&v:hands)require(v.size()==count,"HOI ragged hand vertex sequence");
  const size_t V=(count+3)/4,F=frames.size();
  for(size_t part=0;part<raw.parts.size();++part){
    const auto&tree=*impl_->trees[part];std::vector<Points> local(F,Points(V));
    std::vector<std::vector<double>> lower(F,std::vector<double>(V));std::vector<size_t> first(F);
    Points queries;queries.reserve(F);
    for(size_t f=0;f<F;++f){const auto&p=raw.parts[part].poses[frames[f]];double best=std::numeric_limits<double>::infinity();
      for(size_t v=0;v<V;++v){const Vec3 d=hands[frames[f]][4*v]-p.block<3,1>(0,3);
        require(d.allFinite(),"HOI nonfinite hand vertices");
        // tvj,tji->tvi contracts the noncontiguous matrix column sequentially.
        for(int k=0;k<3;++k)local[f][v](k)=(d(0)*p(0,k)+d(1)*p(1,k))+d(2)*p(2,k);
        Vec3 lb;for(int k=0;k<3;++k)lb(k)=std::max(tree.mins()[k]-local[f][v](k),0.)+std::max(local[f][v](k)-tree.maxes()[k],0.);
        lower[f][v]=std::sqrt((lb(0)*lb(0)+lb(1)*lb(1))+lb(2)*lb(2));
        if(lower[f][v]<best){best=lower[f][v];first[f]=v;}
      }
      queries.push_back(local[f][first[f]]);
    }
    auto best=tree.query(queries,upper);std::vector<double> ub(F);for(size_t f=0;f<F;++f)ub[f]=std::min(best[f],upper);
    struct Candidate{size_t frame,vertex;};std::vector<Candidate> candidates;std::vector<double> bounds;
    for(size_t f=0;f<F;++f)for(size_t v=0;v<V;++v)if(v!=first[f]&&lower[f][v]<=ub[f]+1e-9){candidates.push_back({f,v});bounds.push_back(ub[f]);}
    if(!candidates.empty()){
      const auto cuts=quantile_cuts(bounds);std::array<std::vector<size_t>,16> groups;
      for(size_t i=0;i<candidates.size();++i)groups[std::lower_bound(cuts.begin(),cuts.end(),bounds[i])-cuts.begin()].push_back(i);
      for(const auto&group:groups)if(!group.empty()){
        double bound=0;Points points;for(auto i:group){bound=std::max(bound,bounds[i]);points.push_back(local[candidates[i].frame][candidates[i].vertex]);}
        const auto distances=tree.query(points,std::min(upper,bound+1e-9));
        for(size_t i=0;i<group.size();++i){const auto f=candidates[group[i]].frame;best[f]=std::min(best[f],distances[i]);}
      }
    }
    for(size_t f=0;f<F;++f)output(frames[f])=std::min(output(frames[f]),best[f]);
  }
  return output;
}
}
