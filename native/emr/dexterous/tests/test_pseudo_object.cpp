#include "pseudo_object.hpp"
#include <bit>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace htmr::emr;
namespace {
struct Reader {
  std::ifstream stream;
  explicit Reader(const char *p):stream(p,std::ios::binary) {
    if(!stream) throw std::runtime_error("cannot open independent original fixture");
  }
  template<class T> T get() {
    T value; stream.read(reinterpret_cast<char*>(&value),sizeof(value));
    if(!stream) throw std::runtime_error("truncated pseudo-object fixture");
    return value;
  }
  std::string text(size_t n) {
    std::string value(n,'\0');stream.read(value.data(),n);
    if(!stream) throw std::runtime_error("truncated fixture string");
    return value;
  }
};
size_t compared=0,mismatches=0;
std::string context;
void exact(double value,double expected,const std::string &field) {
  ++compared;
  if(std::bit_cast<uint64_t>(value)!=std::bit_cast<uint64_t>(expected)) {
    if(mismatches<30) std::cerr<<context<<" "<<field<<" actual="<<std::hexfloat<<value
       <<" expected="<<expected<<std::defaultfloat<<"\n";
    ++mismatches;
  }
}
void require(bool ok,const std::string &message) {
  if(!ok) throw std::runtime_error(context+": "+message);
}
void plane(Reader &r,const DexterousHandPlane &p,const std::string &field) {
  for(int j=0;j<3;++j) exact(p.normal[j],r.get<double>(),field+" normal"+std::to_string(j));
  exact(p.offset,r.get<double>(),field+" offset");
}
void contracts() {
  PreparedHumanHand h;HandAnchors a;HandPseudoObjectTrace tr;
  require(prepare_hand_pseudo_object(h,a,{},&tr).empty(),"empty clip");
  require(tr.frame_hull.empty(),"empty trace");
  HandPseudoObjectOptions opts; opts.k=-1;
  bool threw=false;
  try { prepare_hand_pseudo_object(h,a,opts); } catch(const std::invalid_argument&) { threw=true; }
  require(threw,"negative window must fail");
  opts.k=0; opts.min_inradius=-.01;threw=false;
  try { prepare_hand_pseudo_object(h,a,opts); } catch(const std::invalid_argument&) { threw=true; }
  require(threw,"negative minimum must fail");
  a.resize(1);threw=false;
  try { prepare_hand_pseudo_object(h,a); } catch(const std::invalid_argument&) { threw=true; }
  require(threw,"frame count mismatch must fail");
}
} // namespace
int main(int argc,char **argv) {
  try {
    if(argc!=2) throw std::runtime_error("usage: test-pseudo-object independent-original.bin");
    contracts();
    Reader r(argv[1]); require(r.text(8)=="HTPSO001","fixture magic");
    uint32_t cases=r.get<uint32_t>();
    for(uint32_t c=0;c<cases;++c) {
      context=r.text(r.get<uint32_t>());
      uint32_t T=r.get<uint32_t>();HandPseudoObjectOptions opts;
      opts.k=r.get<uint32_t>();opts.min_points=r.get<uint32_t>();
      opts.plane_buckets=r.get<uint32_t>();opts.min_inradius=r.get<double>();
      PreparedHumanHand h;h.side="right";h.fps=30;h.frames.resize(T);
      for(auto &f:h.frames) {
        for(auto &p:f.keypoints) for(int j=0;j<3;++j) p[j]=r.get<double>();
        // Prove the sidecar obtains the original frame from source keypoints.
        f.palm.setConstant(NAN);
      }
      HandAnchors anchors(T);
      for(auto &f:anchors) for(auto &a:f) for(int j=0;j<3;++j) a.point[j]=r.get<double>();
      for(auto &f:anchors) for(auto &a:f) a.active=r.get<uint8_t>();
      HandPseudoObjectTrace tr;
      auto frames=prepare_hand_pseudo_object(h,anchors,opts,&tr);
      require(frames.size()==T,"frame count");
      for(uint32_t t=0;t<T;++t) require(tr.frame_hull[t]==r.get<int32_t>(),"hull index t="+std::to_string(t));
      for(uint32_t t=0;t<T;++t) for(int j=0;j<2;++j)
        require(tr.frame_range[t][j]==r.get<int32_t>(),"range t="+std::to_string(t));
      for(uint32_t t=0;t<T;++t) require(tr.widened[t]==bool(r.get<uint8_t>()),"widened");
      uint32_t nh=r.get<uint32_t>(); require(tr.inradii.size()==nh,"registered hull count");
      for(uint32_t i=0;i<nh;++i) {
        require(tr.num_points[i]==int(r.get<uint32_t>()),"cloud point count");
        exact(tr.inradii[i],r.get<double>(),"inradius hull="+std::to_string(i));
        uint32_t nv=r.get<uint32_t>();require(tr.vertices[i].size()==nv,"hull vertex count");
        for(uint32_t v=0;v<nv;++v) for(int j=0;j<3;++j)
          exact(tr.vertices[i][v][j],r.get<double>(),"local vertex");
        uint32_t np=r.get<uint32_t>();require(tr.local_planes[i].size()==np,"local plane count");
        for(uint32_t p=0;p<np;++p) plane(r,tr.local_planes[i][p],"local plane");
      }
      uint32_t H=r.get<uint32_t>();
      for(uint32_t t=0;t<T;++t) {
        const auto &f=frames[t];
        require(f.object_planes.size()==H,"padded plane count");
        exact(f.targets.has_object,r.get<double>(),"has_object");
        require(f.object_parts.size()==1,"part count");
        exact(f.object_parts[0],r.get<double>(),"part mask");
        for(int j=0;j<3;++j) exact(f.object_center[j],r.get<double>(),"world center");
        exact(f.object_radius,r.get<double>(),"radius");
        for(uint32_t p=0;p<H;++p) plane(r,f.object_planes[p],"world plane t="+std::to_string(t)+" p="+std::to_string(p));
      }
      std::cout<<context<<" checked\n";
    }
    require(r.stream.peek()==EOF,"trailing fixture data");
    std::cout<<"cases="<<cases<<" scalar_comparisons="<<compared<<" byte_mismatches="<<mismatches<<"\n";
    return mismatches?1:0;
  } catch(const std::exception &e) {std::cerr<<e.what()<<"\n";return 2;}
}
