#include "result.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include <stdexcept>
namespace {
void expect_json(const std::string& actual, const std::string& expected,
                 const std::string& context) {
 if(actual!=expected) {
  std::size_t offset=0;
  while(offset<actual.size()&&offset<expected.size()&&actual[offset]==expected[offset])++offset;
  throw std::runtime_error(context+"; first differing byte="+std::to_string(offset)+
   "\nactual ("+std::to_string(actual.size())+"): "+actual+
   "\nexpected ("+std::to_string(expected.size())+"): "+expected);
 }
}
void json_contract() {
 using V=umr::Value;
 // Unsorted keys at both depths; literal expectations are independent of the writer.
 auto nested=V::object();
 nested.set("é",V::string("😀\n\t\"\\"));
 nested.set("a",V::array());
 auto items=V::array();
 items.items={nested,V::object(),V::string("中\x7f"),V::logical(true)};
 auto value=V::object();
 value.set("z",V::string("fin"));
 value.set("😀",V::string("é"));
 value.set("a",items);
 const std::string compact=R"JSON({"a": [{"a": [], "\u00e9": "\ud83d\ude00\n\t\"\\"}, {}, "\u4e2d\u007f", true], "z": "fin", "\ud83d\ude00": "\u00e9"})JSON";
 const std::string pretty=R"JSON({
 "a": [
  {
   "a": [],
   "\u00e9": "\ud83d\ude00\n\t\"\\"
  },
  {},
  "\u4e2d\u007f",
  true
 ],
 "z": "fin",
 "\ud83d\ude00": "\u00e9"
})JSON";
 expect_json(htmr::emr::result_json(value),compact,"nested compact ASCII JSON bytes");
 expect_json(htmr::emr::result_json(value,1),pretty,
             "nested indent=1 ASCII JSON bytes (no final newline)");
 const auto controls=V::string(std::string("\b\f\n\r\t\0\x01",7)+"\\n");
 const std::string escaped_controls=R"JSON("\b\f\n\r\t\u0000\u0001\\n")JSON";
 expect_json(htmr::emr::result_json(controls),escaped_controls,"control escapes and literal backslash-n");
 expect_json(htmr::emr::result_json(controls,1),escaped_controls,"indent=1 control escapes");
}
}
int main(){using namespace htmr::emr;json_contract();LocomotionResult r;r.robot="unitree_g1";r.fps=60.;r.joint_names={"joint"};r.q=Eigen::MatrixXd::Zero(3,8);r.q.col(3).setOnes();r.q(1,7)=-0.;r.meta.set("source",umr::Value::string("clips/walk.npz"));r.meta.set("label",umr::Value::string("é😀"));auto path=std::filesystem::temp_directory_path()/"htmr-emr-result-test.npz";r.save(path);auto s=LocomotionResult::load(path);if(s.q!=r.q||s.joint_names!=r.joint_names||s.fps!=r.fps||s.robot!=r.robot||!s.meta.find("label")||s.meta.find("label")->kind!=umr::Value::Kind::String||s.meta.find("label")->text!="é😀"||!s.meta.find("source")||s.meta.find("source")->text!="clips/walk.npz")throw std::runtime_error("result roundtrip");auto arrays=umr::load_cache(path);const umr::Array*meta=nullptr;for(const auto&[key,array]:arrays)if(key=="meta_json")meta=&array;if(!meta)throw std::runtime_error("missing serialized meta_json");std::string expected="{\"label\": \"\\u00e9\\ud83d\\ude00\", \"robot\": \"unitree_g1\", \"root_link\": \"pelvis\", \"source\": \"clips/walk.npz\", \"timing\": {}}";if(umr::unicode_scalar_text(*meta)!=expected)throw std::runtime_error("NPZ meta_json differs from json.dumps(sort_keys=True, ensure_ascii=True) contract");std::filesystem::remove(path);r.meta.set("source",umr::Value::string("/bad/path"));bool failed=false;try{r.save(path);}catch(const std::invalid_argument&){failed=true;}if(!failed)throw std::runtime_error("absolute metadata path accepted");}
