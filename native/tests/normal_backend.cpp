#include "umr/normal_backend.hpp"

#include <future>
#include <stdexcept>
struct Backend final : umr::NormalJacobianBackend {
 std::vector<double> compute(const std::vector<double>&,const std::vector<double>&,size_t) override {return {};}
};
void require(bool condition) {if(!condition)throw std::runtime_error("backend scope invariant failed");}
int main() {
 Backend first, second;
 require(!umr::normal_jacobian_backend());
 {umr::NormalBackendScope scope(&first);
  require(umr::normal_jacobian_backend()==&first);
  auto future=std::async(std::launch::async,[&]{
   require(!umr::normal_jacobian_backend());
   umr::NormalBackendScope scope2(&second);
   require(umr::normal_jacobian_backend()==&second);
  });future.get();
  try {umr::NormalBackendScope inner(&second);throw std::runtime_error("expected");}catch(const std::runtime_error&){}
  require(umr::normal_jacobian_backend()==&first);
 }
 require(!umr::normal_jacobian_backend());
}
