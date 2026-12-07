#include "umr/source_setup.hpp"
#include "umr/joblib_compression.hpp"
#include "umr/pickle.hpp"
#include <zlib.h>
#include <fstream>
#include <iostream>
#include <unistd.h>
using namespace umr;
namespace {
void require(bool v, const char* m) { if (!v) throw std::runtime_error(m); }
std::vector<std::byte> bytes(const std::string& s) { return {reinterpret_cast<const std::byte*>(s.data()), reinterpret_cast<const std::byte*>(s.data()+s.size())}; }
std::vector<std::byte> compress(const std::vector<std::byte>& input, int window) {
 z_stream z{}; require(deflateInit2(&z,6,Z_DEFLATED,window,8,Z_DEFAULT_STRATEGY)==Z_OK,"deflate init");
 std::vector<std::byte> out(input.size()*2+256); z.next_in=(Bytef*)input.data(); z.avail_in=input.size(); z.next_out=(Bytef*)out.data(); z.avail_out=out.size();
 int status=deflate(&z,Z_FINISH); auto n=z.total_out; deflateEnd(&z); require(status==Z_STREAM_END,"deflate"); out.resize(n); return out;
}
std::string sequence(bool trans) {
 std::string s="(dVpose_aa\n(l(lF0.0\naF1.0\naa(lF2.0\naF3.0\naa(lF4.0\naF5.0\naasVnum_frames\nI3\ns";
 if(trans) s+="Vtrans_orig\n(l(lF0.0\naF0.0\naF0.0\naa(lF1.0\naF0.0\naF0.0\naa(lF2.0\naF0.0\naF0.0\naas";
 return s;
}
struct Temp {
 std::filesystem::path path;
 Temp(){char name[]="/tmp/umr-collection-XXXXXX"; auto p=mkdtemp(name); require(p,"mkdtemp");path=p;}
 ~Temp(){std::error_code e;std::filesystem::remove_all(path,e);}
};
}
int main(int argc,char** argv) { try {
 if(argc==2 && std::string(argv[1])=="compression") {
  auto raw=bytes("deterministic RFC1950 joblib regression payload");
  for(int w=9;w<=15;++w) {auto packed=compress(raw,w); require(decompress_joblib(packed)==raw,"window decode"); packed.resize(packed.size()-3); bool bad=false;try{decompress_joblib(packed);}catch(const Error&){bad=true;}require(bad,"truncated accepted");}
  auto invalid=bytes("\x18\x00raw"); require(decompress_joblib(invalid)==invalid,"invalid header must not decode");
  require(decompress_joblib(decompress_joblib(compress(compress(raw,9),10)))==raw,"nested decode");
 } else {
  for (const auto& encoded : {std::string("(dF1.5\nI1\nsF2.5\nI2\ns."),std::string("(d(I1\ntI1\ns(I2\ntI2\ns."),std::string("(dI00\nI1\nsI01\nI2\ns.")}) {
   auto dict=decode_pickle(bytes(encoded));require(dict->entries.size()==2,"distinct typed dictionary keys collapsed");
  }
  auto same=decode_pickle(bytes("(dI1\nI2\nsF1.0\nI3\ns."));require(same->entries.size()==1 && same->entries[0].second->integer==3,"equal numeric keys must replace");
  Temp temp; auto path=temp.path/"collection.joblib";
  auto data=compress(compress(bytes("(dVz-last\n"+sequence(false)+"sI7\n"+sequence(true)+"sVa-first\n"+sequence(true)+"s."),9),10);
  std::ofstream file(path,std::ios::binary); file.write((char*)data.data(),data.size());file.close();
  auto [name,m]=select_smpl_motion(path,"",0);require(name=="z-last","insertion order");require(m.translation_defaulted,"missing translation flag");require(m.translation.equal(at::zeros({3,3},at::kFloat)),"zero translation");require(motion_frame_count(m)==3,"frame count");
  m.frame_count=2;require(motion_frame_count(m)==2,"frame override");
  auto [numeric,n]=select_smpl_motion(path,"",1);auto key=motion_sequence_key(n,numeric);require(key.dtype=="<i8" && key.shape.empty(),"typed numeric key");require(array_tensor(key).item<int64_t>()==7,"numeric key value");require(!n.translation_defaulted,"explicit translation flag");
  auto [named,s]=select_smpl_motion(path,"a-first",0);require(named=="a-first","named selection");
  for(auto index:{-1,3}) {bool bad=false;try{select_smpl_motion(path,"",index);}catch(const Error&e){bad=e.category=="IndexError";}require(bad,"index bounds");}
  bool missing=false;try{select_smpl_motion(path,"missing",0);}catch(const Error&e){missing=e.category=="TypeError";}require(missing,"mixed-key missing selection semantics");
  auto args=Value::object();args.set("seq_index",Value::integer("0"));args.set("max_frames",Value::integer("0"));args.set("data",Value::string(path.string()));args.set("start",Value::integer("1"));args.set("end",Value::integer("3"));args.set("stride",Value::integer("1"));
  bool rejected=false;try{prepare_smpl_source(args,temp.path);}catch(const Error&e){rejected=e.category=="IndexError" && std::string(e.what()).find("translation")!=std::string::npos;}require(rejected,"post-slice default translation bounds");
 }
 std::cout<<"native collection/compression contract passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
