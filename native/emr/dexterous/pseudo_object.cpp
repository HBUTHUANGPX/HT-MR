#include "pseudo_object.hpp"
#include <Eigen/Geometry>
#include <Highs.h>
#include <libqhull_r/qhull_ra.h>
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <map>
#include <memory>
#include <numeric>
#include <stdexcept>

// Deliberately no Eigen/alternative-BLAS fallback: changes in reduction order
// can change whether a hull at min_inradius is accepted.
extern "C" {
void scipy_cblas_dgemm64_(int, int, int, int64_t, int64_t, int64_t, double,
                        const double *, int64_t, const double *, int64_t,
                        double, double *, int64_t);
void scipy_cblas_dgemv64_(int, int, int64_t, int64_t, double, const double *,
                        int64_t, const double *, int64_t, double, double *, int64_t);
}
namespace htmr::emr {
namespace {
using V = Eigen::Vector3d;
using M = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
using Key = std::pair<int, int>;
constexpr Key none{-1, -1};
double dot(const V &a, const V &b) {
  return (a[0]*b[0] + a[1]*b[1]) + a[2]*b[2];
}
V normalize(const V &v) { return v / std::max(std::sqrt(dot(v,v)), 1e-12); }
M wrist(const PreparedHumanHandFrame &f) {
  const auto &kp = f.keypoints;
  V forward = normalize(kp[9]-kp[0]), a = kp[17]-kp[5];
  a = normalize(a-dot(a,forward)*forward);
  M r;
  r.col(0)=forward; r.col(1)=a; r.col(2)=forward.cross(a);
  return r;
}
std::vector<double> gemv(const double *a, int rows, int stride, const V &v) {
  std::vector<double> result(rows);
  if(rows) scipy_cblas_dgemv64_(101,111,rows,3,1.,a,stride,v.data(),1,0.,result.data(),1);
  return result;
}
struct Hull {
  std::vector<double> equations; // [H,4], original Qhull facet order
  HandPoints vertices;          // ascending original point index (SciPy)
  int num_points = 0;
  double inradius = 0, radius = 0;
  V center = V::Zero();
  bool valid = false;
};
Hull convex(const HandPoints &points) {
  Hull out;
  out.num_points=points.size();
  if(points.size()<4) return out;
  if(points.size()>INT_MAX) throw std::length_error("pseudo-object Qhull point count");
  std::vector<double> x;
  for(const auto &v:points) {
    if(!v.allFinite()) return out; // original ConvexHullSDF empty field
    for(int j=0;j<3;++j) x.push_back(v[j]);
  }
  auto close_file=[](FILE *f) { std::fclose(f); };
  std::unique_ptr<FILE, decltype(close_file)> errors(std::tmpfile(), close_file);
  if(!errors) throw std::runtime_error("pseudo-object Qhull diagnostic stream");
  qhT context; qhT *qh=&context;
  qh_zero(qh,errors.get());
  // scipy.spatial.ConvexHull defaults: required Qt, no Qx in dimension 3.
  char flags[]="qhull Qt";
  int status=qh_new_qhull(qh,3,points.size(),x.data(),False,flags,nullptr,errors.get());
  if(!status) {
    facetT *facet;
    FORALLfacets {
      for(int j=0;j<3;++j) out.equations.push_back(facet->normal[j]);
      out.equations.push_back(facet->offset);
    }
    std::vector<int> ids;
    vertexT *vertex;
    FORALLvertices { ids.push_back(qh_pointid(qh,vertex->point)); }
    std::sort(ids.begin(),ids.end());
    for(int id:ids) out.vertices.push_back(points[id]);
  }
  qh_freeqhull(qh,!qh_ALL);
  int remaining,bytes; qh_memfreeshort(qh,&remaining,&bytes);
  // Geometric Qhull failures match ConvexHullSDF's empty field; resource
  // failure must not be silently reinterpreted as missing geometry.
  if(status==qh_ERRmem) throw std::bad_alloc();
  return out;
}
double inradius(const Hull &h) {
  const int H=h.equations.size()/4, N=h.vertices.size();
  if(!H) return 0;
  std::vector<double> v(N*3), width(H,-INFINITY), b(H);
  V mean=V::Zero();
  for(int i=0;i<N;++i) for(int j=0;j<3;++j) {
    v[i*3+j]=-(h.vertices[i][j]*1000.);
    mean[j]+=h.vertices[i][j];
  }
  for(int j=0;j<3;++j) mean[j]=(mean[j]/N)*1000.;
  for(int j=0;j<H;++j) b[j]=h.equations[j*4+3]*1000.;
  // Bound temporary storage independently of clip/hull size.
  const int chunk=std::max(1,(1<<20)/H);
  for(int start=0;start<N;start+=chunk) {
    int count=std::min(chunk,N-start);
    std::vector<double> product(size_t(count)*H);
    scipy_cblas_dgemm64_(101,111,112,count,H,3,1.,v.data()+start*3,3,
                        h.equations.data(),4,0.,product.data(),H);
    for(int i=0;i<count;++i) for(int j=0;j<H;++j)
      width[j]=std::max(width[j],product[i*H+j]-b[j]);
  }
  double upper=.5*(*std::min_element(width.begin(),width.end()));
  auto nmean=gemv(h.equations.data(),H,4,mean);
  double peak=-INFINITY;
  for(int j=0;j<H;++j) peak=std::max(peak,nmean[j]+b[j]);
  double lower=-peak;
  if(upper-lower<=1e-9) return std::max(0.,lower)/1000.;
  Highs highs;
  highs.setOptionValue("output_flag",false);
  highs.setOptionValue("simplex_strategy",1); // SciPy dual simplex
  HighsLp lp;
  lp.num_col_=4; lp.num_row_=H;
  lp.col_cost_={0.,0.,0.,-1.};
  lp.col_lower_={-kHighsInf,-kHighsInf,-kHighsInf,0.};
  lp.col_upper_=std::vector<double>(4,kHighsInf);
  lp.row_lower_=std::vector<double>(H,-kHighsInf);
  for(double value:b) lp.row_upper_.push_back(-value);
  lp.a_matrix_.format_=MatrixFormat::kColwise;
  lp.a_matrix_.start_.clear(); // HighsSparseMatrix starts with one zero.
  for(int j=0;j<4;++j) {
    lp.a_matrix_.start_.push_back(lp.a_matrix_.value_.size());
    for(int i=0;i<H;++i) {
      double value=j==3?1.:h.equations[i*4+j];
      if(value!=0.) { // scipy.sparse.csc_array drops exact zero entries
        lp.a_matrix_.index_.push_back(i); lp.a_matrix_.value_.push_back(value);
      }
    }
  }
  lp.a_matrix_.start_.push_back(lp.a_matrix_.value_.size());
  if(highs.passModel(lp)==HighsStatus::kError)
    throw std::runtime_error("pseudo-object HiGHS rejected Chebyshev LP");
  auto status=highs.run();
  double r=(status!=HighsStatus::kError && highs.getModelStatus()==HighsModelStatus::kOptimal)
      ?highs.getSolution().col_value[3]:lower; // original linprog failure fallback
  return std::min(std::max({r,lower,0.}),upper)/1000.;
}
int plane_count(int n, bool buckets) {
  if(!buckets) return ((std::max(1,n)+63)/64)*64;
  for(int b=16;;b*=2) {
    if(n<=b) return b;
    if(n<=b*3/2) return b*3/2;
    if(b>INT_MAX/3) throw std::length_error("pseudo-object plane bucket");
  }
}
} // namespace

std::vector<DexterousHandFrame> prepare_hand_pseudo_object(
    const PreparedHumanHand &human, const HandAnchors &anchors,
    const HandPseudoObjectOptions &options, HandPseudoObjectTrace *trace) {
  if(human.frames.size()!=anchors.size()) throw std::invalid_argument("pseudo-object frame count");
  if(options.k<0 || !(options.min_inradius>=0) || !std::isfinite(options.min_inradius))
    throw std::invalid_argument("pseudo-object window/inradius");
  if(human.frames.size()>INT_MAX) throw std::length_error("pseudo-object frame count");
  const int T=human.frames.size();
  std::vector<M> rotations;
  std::vector<HandPoints> points(T);
  std::vector<int> anchor_frames;
  for(int t=0;t<T;++t) {
    rotations.push_back(wrist(human.frames[t]));
    const auto &r=rotations.back();
    // REGIONS[15:18] = palm, upper_palm, pinky_base: all excluded.
    for(int region=0;region<15;++region) if(anchors[t][region].active) {
      V d=anchors[t][region].point-human.frames[t].keypoints[0], local;
      for(int j=0;j<3;++j) local[j]=(r(0,j)*d[0]+r(1,j)*d[1])+r(2,j)*d[2];
      points[t].push_back(local);
    }
    if(!points[t].empty()) anchor_frames.push_back(t);
  }
  std::map<Key,Hull> built;
  std::map<Key,int> used;
  std::vector<Key> hull_keys;
  auto key_of=[&](int a,int b)->Key {
    return b<=a?none:Key{anchor_frames[a],anchor_frames[b-1]+1};
  };
  auto valid=[&](Key key) {
    if(key==none) return false;
    auto found=built.find(key);
    if(found==built.end()) {
      HandPoints cloud;
      for(int t=key.first;t<key.second;++t)
        cloud.insert(cloud.end(),points[t].begin(),points[t].end());
      Hull h;
      h.num_points=cloud.size();
      if(cloud.size()>=size_t(std::max(4,options.min_points))) h=convex(cloud);
      h.inradius=inradius(h);
      h.valid=!h.equations.empty() && h.inradius>=options.min_inradius;
      found=built.emplace(key,std::move(h)).first;
    }
    return found->second.valid;
  };
  HandPseudoObjectTrace info;
  int max_planes=1;
  for(int t=0;t<T;++t) {
    int a=std::max<int64_t>(0,int64_t(t)-options.k),
        b=std::min<int64_t>(T,int64_t(t)+options.k+1);
    int i0=std::lower_bound(anchor_frames.begin(),anchor_frames.end(),a)-anchor_frames.begin(),
        i1=std::lower_bound(anchor_frames.begin(),anchor_frames.end(),b)-anchor_frames.begin();
    Key key=key_of(i0,i1);
    bool widened=false;
    if(!valid(key) && !anchor_frames.empty()) {
      widened=true;
      std::vector<Key> steps{{i0,i1}};
      auto step_at=[&](int m) {
        while(int(steps.size())<=m) {
          auto [lo,hi]=steps.back();
          if(hi<int(anchor_frames.size()) && (lo==0 || anchor_frames[hi]-t<=t-anchor_frames[lo-1]))
            steps.emplace_back(lo,hi+1);
          else steps.emplace_back(lo-1,hi);
        }
        return key_of(steps[m].first,steps[m].second);
      };
      int last=anchor_frames.size()-(i1-i0),bad=0,good=-1,m=1;
      while(m<last) {
        if(valid(step_at(m))) { good=m; break; }
        bad=m; m*=2;
      }
      if(good<0 && last>=1 && valid(step_at(last))) good=last;
      if(good<0) key=none;
      else {
        while(good-bad>1) {
          int mid=(good+bad)/2;
          if(valid(step_at(mid))) good=mid; else bad=mid;
        }
        key=step_at(good); a=key.first; b=key.second;
      }
    }
    int index=-1;
    if(valid(key)) {
      if(!used.count(key)) {
        auto &h=built.at(key);
        V lo=h.vertices[0],hi=lo;
        for(const V &v:h.vertices) for(int j=0;j<3;++j) {
          lo[j]=std::min(lo[j],v[j]); hi[j]=std::max(hi[j],v[j]);
        }
        h.center=.5*(lo+hi);
        for(const V &v:h.vertices) { V d=v-h.center; h.radius=std::max(h.radius,std::sqrt(dot(d,d))); }
        used[key]=hull_keys.size(); hull_keys.push_back(key);
        max_planes=std::max(max_planes,int(h.equations.size()/4));
      }
      index=used.at(key);
    }
    info.frame_hull.push_back(index); info.frame_range.push_back({a,b}); info.widened.push_back(widened);
  }
  const int H=plane_count(max_planes,options.plane_buckets);
  std::vector<DexterousHandFrame> frames(T);
  for(int t=0;t<T;++t) {
    auto &f=frames[t];
    f.object_planes.assign(H,{V::Zero(),-1e3});
    f.object_parts=Eigen::VectorXd::Ones(1);
    int index=info.frame_hull[t];
    f.targets.has_object=index>=0?1.:0.;
    if(index<0) continue;
    const auto &h=built.at(hull_keys[index]);
    const M &r=rotations[t]; const V &o=human.frames[t].keypoints[0];
    int count=h.equations.size()/4;
    std::vector<double> nw(count*3);
    scipy_cblas_dgemm64_(101,111,112,count,3,3,1.,h.equations.data(),4,
                        r.data(),3,0.,nw.data(),3);
    auto offsets=gemv(nw.data(),count,3,o);
    for(int j=0;j<count;++j)
      f.object_planes[j]={V(nw[j*3],nw[j*3+1],nw[j*3+2]),h.equations[j*4+3]-offsets[j]};
    auto center=gemv(r.data(),3,3,h.center);
    for(int j=0;j<3;++j) f.object_center[j]=center[j]+o[j];
    f.object_radius=h.radius;
  }
  if(trace) {
    for(Key key:hull_keys) {
      const auto &h=built.at(key);
      info.num_points.push_back(h.num_points); info.inradii.push_back(h.inradius);
      info.vertices.push_back(h.vertices);
      std::vector<DexterousHandPlane> planes;
      for(size_t j=0;j<h.equations.size();j+=4)
        planes.push_back({V(h.equations[j],h.equations[j+1],h.equations[j+2]),h.equations[j+3]});
      info.local_planes.push_back(std::move(planes));
    }
    *trace=std::move(info);
  }
  return frames;
}
} // namespace htmr::emr
